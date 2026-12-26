#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace tactics::testing {

// Minimal blocking-handshake, polled RFC 6455 text client for 127.0.0.1
// (test-only: the shipped native app never connects). Sends masked frames,
// answers pings, and surfaces complete text messages.
class WsClient {
 public:
  WsClient() = default;
  ~WsClient() { Close(); }
  WsClient(const WsClient&) = delete;
  WsClient& operator=(const WsClient&) = delete;

  bool Connect(uint16_t port, std::string* error);
  bool Send(const std::string& text);
  // Waits up to timeoutMs for traffic and appends complete text messages to
  // *out. Returns false once the connection is closed.
  bool Poll(int timeoutMs, std::vector<std::string>* out);
  // Non-blocking service while the caller is busy elsewhere (e.g. rendering a
  // video frame): drains the socket, answers server pings and holds complete
  // text messages for the next Poll. Without it a long render stretch leaves
  // the server's keepalive pings unanswered and it drops the connection as
  // idle (issue #449).
  void KeepAlive();
  // Diagnostics: wall-clock ms (steady clock) of the last byte received, the
  // last text message received, and why the connection ended ("" if open).
  int64_t lastRecvMs() const { return lastRecvMs_; }
  const std::string& lastMessage() const { return lastMessage_; }
  const std::string& closeInfo() const { return closeInfo_; }
  void Close();
  bool open() const { return fd_ >= 0 && !closed_; }

 private:
  bool SendRaw(const std::string& bytes);
  bool SendFrame(uint8_t opcode, const std::string& payload);
  void Parse(std::vector<std::string>* out);
  void Receive();

  int fd_ = -1;
  bool closed_ = false;
  std::string inbuf_;
  std::vector<std::string> pending_;  // Text messages KeepAlive() already parsed.
  int64_t lastRecvMs_ = 0;
  std::string lastMessage_;
  std::string closeInfo_;
};

}  // namespace tactics::testing
