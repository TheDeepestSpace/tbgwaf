#include "server/RoomLauncher.h"

#include <chrono>
#include <thread>

#include "net/Json.h"
#include "server/HttpClient.h"
#include "server/Log.h"

namespace tactics::server {

namespace {

using net::Json;

std::string Substitute(std::string text, const std::string& key, const std::string& value) {
  for (size_t at = text.find(key); at != std::string::npos; at = text.find(key, at + value.size())) {
    text.replace(at, key.size(), value);
  }
  return text;
}

class MachinesLauncher : public RoomLauncher {
 public:
  explicit MachinesLauncher(MachinesConfig config) : config_(std::move(config)) {
    if (!ParseHttpUrl(config_.apiUrl, &api_)) log::Error("rooms: bad Machines API URL %s", config_.apiUrl.c_str());
  }

  bool Start(const std::string& room, RoomMachine* out, std::string* error) override {
    Json env;
    for (const auto& [k, v] : config_.env) env.Set(k, v);
    env.Set("TBGWAF_MODE", "room");
    env.Set("TBGWAF_ROOM_NAME", room);
    Json guest;
    guest.Set("cpu_kind", "shared");
    guest.Set("cpus", 1);
    guest.Set("memory_mb", config_.memoryMb);
    Json port443, port80;
    port443.Set("port", 443);
    port443.Set("handlers", Json(Json::Array{Json("tls"), Json("http")}));
    port80.Set("port", 80);
    port80.Set("handlers", Json(Json::Array{Json("http")}));
    port80.Set("force_https", Json(true));
    Json service;
    service.Set("protocol", "tcp");
    service.Set("internal_port", 8080);
    service.Set("ports", Json(Json::Array{port443, port80}));
    // The lobby owns the lifecycle: never auto-stop a room mid-match, never
    // boot one on stray traffic.
    service.Set("autostop", "off");
    service.Set("autostart", Json(false));
    Json restart;
    restart.Set("policy", "no");
    Json metadata;
    metadata.Set("tbgwaf_room", room);
    Json machineConfig;
    machineConfig.Set("image", config_.image);
    machineConfig.Set("env", env);
    machineConfig.Set("guest", guest);
    machineConfig.Set("services", Json(Json::Array{service}));
    machineConfig.Set("restart", restart);
    machineConfig.Set("metadata", metadata);
    machineConfig.Set("auto_destroy", Json(true));  // Gone once its room server exits.
    Json body;
    body.Set("region", config_.region);
    body.Set("config", machineConfig);

    Json created;
    if (!Call("POST", "/v1/apps/" + config_.app + "/machines", body.Dump(), 30000, &created, error)) {
      return false;
    }
    RoomMachine m = FromJson(created);
    if (m.id.empty()) {
      *error = "Machines API returned no machine id";
      return false;
    }
    m.room = room;
    log::Info("rooms: machine %s created for room %s", m.id.c_str(), room.c_str());
    Json waited;
    if (!Call("GET",
              "/v1/apps/" + config_.app + "/machines/" + m.id + "/wait?state=started&timeout=" +
                  std::to_string(config_.startTimeoutS),
              "", (config_.startTimeoutS + 5) * 1000, &waited, error)) {
      Stop(m);
      return false;
    }
    // Started is not listening yet: wait for the room server itself.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(config_.startTimeoutS);
    while (!Healthy(m)) {
      if (std::chrono::steady_clock::now() > deadline) {
        *error = "room machine did not become healthy";
        Stop(m);
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    m.state = "started";
    *out = m;
    return true;
  }

  bool Alive(const RoomMachine& machine) override {
    Json got;
    std::string error;
    if (!Call("GET", "/v1/apps/" + config_.app + "/machines/" + machine.id, "", 10000, &got, &error)) {
      return false;
    }
    return got["state"].IsString() && got["state"].AsString() == "started" && Healthy(machine);
  }

  void Stop(const RoomMachine& machine) override {
    Json ignored;
    std::string error;
    if (!Call("DELETE", "/v1/apps/" + config_.app + "/machines/" + machine.id + "?force=true", "",
              15000, &ignored, &error)) {
      log::Warn("rooms: cannot destroy machine %s: %s", machine.id.c_str(), error.c_str());
    } else {
      log::Info("rooms: machine %s destroyed", machine.id.c_str());
    }
  }

  bool List(std::vector<RoomMachine>* out, std::string* error) override {
    Json list;
    if (!Call("GET", "/v1/apps/" + config_.app + "/machines", "", 15000, &list, error)) return false;
    out->clear();
    for (const Json& m : list.AsArray()) out->push_back(FromJson(m));
    return true;
  }

 private:
  RoomMachine FromJson(const Json& j) const {
    RoomMachine m;
    m.id = j["id"].IsString() ? j["id"].AsString() : "";
    m.state = j["state"].IsString() ? j["state"].AsString() : "";
    const std::string ip = j["private_ip"].IsString() ? j["private_ip"].AsString() : "";
    const Json& meta = j["config"]["metadata"];
    m.room = meta["tbgwaf_room"].IsString() ? meta["tbgwaf_room"].AsString() : "";
    auto fill = [&](const std::string& t) {
      return Substitute(Substitute(Substitute(t, "{id}", m.id), "{app}", config_.app), "{private_ip}", ip);
    };
    m.url = fill(config_.roomUrlTemplate);
    if (!config_.clientUrlTemplate.empty()) m.clientUrl = fill(config_.clientUrlTemplate);
    return m;
  }

  bool Healthy(const RoomMachine& m) {
    HttpUrl url;
    if (!ParseHttpUrl(m.url, &url)) return false;
    HttpResponse response;
    std::string error;
    HttpOptions options;
    options.peer = "room machine";
    return HttpRequestJson("GET", url, "/health", "", 3000, &response, &error, options) &&
           response.status == 200;
  }

  bool Call(const std::string& method, const std::string& path, const std::string& body,
            int timeoutMs, Json* out, std::string* error) {
    HttpOptions options;
    options.peer = "Machines API";
    options.maxResponseBytes = 8u << 20;
    if (!config_.token.empty()) {
      const bool macaroon = config_.token.rfind("FlyV1 ", 0) == 0;
      options.headers.push_back({"Authorization", macaroon ? config_.token : "Bearer " + config_.token});
    }
    HttpResponse response;
    if (!HttpRequestJson(method, api_, path, body, timeoutMs, &response, error, options)) return false;
    if (response.status < 200 || response.status >= 300) {
      *error = "Machines API " + method + " " + path + ": HTTP " + std::to_string(response.status) +
               " " + response.body.substr(0, 300);
      return false;
    }
    if (!response.body.empty() && !Json::Parse(response.body, out)) *out = Json();
    return true;
  }

  MachinesConfig config_;
  HttpUrl api_;
};

}  // namespace

std::unique_ptr<RoomLauncher> MakeMachinesLauncher(MachinesConfig config) {
  return std::make_unique<MachinesLauncher>(std::move(config));
}

}  // namespace tactics::server
