#include "server/LobbyLink.h"

#include <algorithm>
#include <chrono>

#include "net/Json.h"
#include "server/Log.h"

namespace tactics::server {

LobbyLink::LobbyLink(std::string lobbyUrl, std::string secret, std::string room, std::string machine)
    : secret_(std::move(secret)), room_(std::move(room)), machine_(std::move(machine)) {
  urlOk_ = ParseHttpUrl(lobbyUrl, &url_);
  if (!urlOk_) log::Error("room: bad lobby URL '%s'; writes cannot reach the lobby", lobbyUrl.c_str());
  worker_ = std::thread([this] { Run(); });
}

LobbyLink::~LobbyLink() {
  {
    std::lock_guard<std::mutex> lock(mu_);
    stop_ = true;
  }
  cv_.notify_all();
  worker_.join();
}

void LobbyLink::Post(std::string eventJson) {
  {
    std::lock_guard<std::mutex> lock(mu_);
    queue_.push_back(std::move(eventJson));
  }
  cv_.notify_all();
}

size_t LobbyLink::Pending() const {
  std::lock_guard<std::mutex> lock(mu_);
  return queue_.size() + (inFlight_ ? 1 : 0);
}

bool LobbyLink::Flush(int timeoutMs) {
  std::unique_lock<std::mutex> lock(mu_);
  return drained_.wait_for(lock, std::chrono::milliseconds(timeoutMs),
                           [this] { return queue_.empty() && !inFlight_; });
}

void LobbyLink::Run() {
  int failures = 0;
  for (;;) {
    std::string event;
    {
      std::unique_lock<std::mutex> lock(mu_);
      cv_.wait(lock, [this] { return stop_ || !queue_.empty(); });
      if (queue_.empty()) return;  // Stopping with nothing left.
      if (stop_ && failures > 0) return;  // Shutting down and the lobby is unreachable.
      event = queue_.front();
      inFlight_ = true;
    }
    // The event is already JSON: splice it in rather than re-parsing.
    const std::string body = "{\"room\":" + net::Json(room_).Dump() + ",\"machine\":" +
                             net::Json(machine_).Dump() + ",\"events\":[" + event + "]}";
    HttpOptions options;
    options.peer = "lobby";
    options.headers.push_back({"X-Tbgwaf-Secret", secret_});
    options.cancelled = [this] {
      std::lock_guard<std::mutex> lock(mu_);
      return stop_;
    };
    HttpResponse response;
    std::string error;
    const bool sent = urlOk_ && HttpRequestJson("POST", url_, "/internal/room-events", body, 30000,
                                                &response, &error, options);
    std::unique_lock<std::mutex> lock(mu_);
    if (sent && response.status == 200) {
      queue_.pop_front();
      failures = 0;
    } else if (sent && response.status >= 400 && response.status < 500) {
      // Refused (bad secret / malformed): retrying will not help.
      log::Error("room: lobby refused an event (HTTP %d): %s", response.status, response.body.c_str());
      queue_.pop_front();
    } else {
      ++failures;
      log::Warn("room: cannot reach the lobby (%s); retry %d",
                sent ? ("HTTP " + std::to_string(response.status)).c_str() : error.c_str(), failures);
      inFlight_ = false;
      // Backoff, interruptible by shutdown.
      cv_.wait_for(lock, std::chrono::milliseconds(std::min(200 * failures, 5000)), [this] { return stop_; });
      continue;
    }
    inFlight_ = false;
    if (queue_.empty()) drained_.notify_all();
  }
}

}  // namespace tactics::server
