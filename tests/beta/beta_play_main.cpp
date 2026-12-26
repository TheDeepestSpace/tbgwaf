// tactics_beta_play: beta tester L1 play API (issue #459).
//
//   tactics_beta_play --server build/tbgwaf_server_testctl [--out DIR]
//       [--max-calls N] [--max-rounds N] [--max-games N] [--run-id ID]
//       [--listen SOCKET | --script FILE.jsonl]
//   tactics_beta_play --replay games/g1/repro.jsonl
//
// Default transport: MCP over stdio (JSON-RPC 2.0, one message per line).
// --listen serves the same JSON-RPC on a Unix socket so an agent can drive a
// long-lived session from separate shell calls (scripts/beta/beta_call.py);
// the process exits after end_session. --script runs {"tool": ..., "args":
// {...}} lines in order and prints each result (manual/CI runs). See
// docs/beta-tester.md.

#include <signal.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "BetaPlay.h"

using tactics::beta::BetaConfig;
using tactics::beta::BetaMcp;
using tactics::beta::BetaSession;
using tactics::beta::Json;

namespace {

volatile sig_atomic_t g_stop = 0;
void OnSignal(int) { g_stop = 1; }

int Usage(const char* argv0, int code) {
  std::fprintf(code ? stderr : stdout,
               "usage: %s --server tbgwaf_server_testctl [--out DIR] [--max-calls N]\n"
               "          [--max-rounds N] [--max-games N] [--run-id ID]\n"
               "          [--listen SOCKET | --script FILE.jsonl]\n"
               "       %s --replay repro.jsonl\n",
               argv0, argv0);
  return code;
}

int ServeSocket(BetaSession& session, const std::string& path) {
  const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  if (path.size() >= sizeof addr.sun_path) {
    std::fprintf(stderr, "socket path too long\n");
    return 2;
  }
  std::strncpy(addr.sun_path, path.c_str(), sizeof addr.sun_path - 1);
  unlink(path.c_str());
  if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0 || listen(fd, 4) != 0) {
    std::perror("bind/listen");
    return 1;
  }
  std::printf("tactics_beta_play listening on %s\n", path.c_str());
  std::fflush(stdout);
  BetaMcp mcp(&session);
  bool ended = false;
  while (!ended && !g_stop) {
    const int conn = accept(fd, nullptr, nullptr);
    if (conn < 0) continue;
    std::string buffer;
    char chunk[65536];
    for (;;) {
      const ssize_t n = read(conn, chunk, sizeof chunk);
      if (n <= 0) break;
      buffer.append(chunk, static_cast<size_t>(n));
      size_t eol;
      while ((eol = buffer.find('\n')) != std::string::npos) {
        const std::string line = buffer.substr(0, eol);
        buffer.erase(0, eol + 1);
        if (line.find("\"end_session\"") != std::string::npos) ended = true;
        std::string reply = mcp.Handle(line);
        if (reply.empty()) continue;
        reply += "\n";
        size_t sent = 0;
        while (sent < reply.size()) {
          const ssize_t w = write(conn, reply.data() + sent, reply.size() - sent);
          if (w <= 0) break;
          sent += static_cast<size_t>(w);
        }
      }
    }
    close(conn);
  }
  close(fd);
  unlink(path.c_str());
  session.EndSession();
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  BetaConfig config;
  std::string listenPath, scriptPath, replayPath;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next = [&]() -> const char* {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s needs a value\n", arg.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--server") config.serverBinary = next();
    else if (arg == "--out") config.outDir = next();
    else if (arg == "--max-calls") config.maxCalls = std::atoi(next());
    else if (arg == "--max-rounds") config.maxRounds = std::atoi(next());
    else if (arg == "--max-games") config.maxGames = std::atoi(next());
    else if (arg == "--run-id") config.runId = next();
    else if (arg == "--listen") listenPath = next();
    else if (arg == "--script") scriptPath = next();
    else if (arg == "--replay") replayPath = next();
    else if (arg == "--help" || arg == "-h") return Usage(argv[0], 0);
    else return Usage(argv[0], 2);
  }

  if (!replayPath.empty()) {
    std::ifstream in(replayPath, std::ios::binary);
    std::stringstream text;
    text << in.rdbuf();
    int mismatches = 0, inputs = 0;
    std::string error;
    if (!tactics::beta::ReplayBetaLog(text.str(), &mismatches, &inputs, &error)) {
      std::fprintf(stderr, "replay failed: %s\n", error.c_str());
      return 1;
    }
    std::printf("replayed %d inputs, %d hash mismatches\n", inputs, mismatches);
    return mismatches == 0 ? 0 : 1;
  }
  if (config.serverBinary.empty()) return Usage(argv[0], 2);

  signal(SIGPIPE, SIG_IGN);
  signal(SIGINT, OnSignal);
  signal(SIGTERM, OnSignal);
  BetaSession session(config);

  if (!listenPath.empty()) return ServeSocket(session, listenPath);

  if (!scriptPath.empty()) {
    std::ifstream in(scriptPath);
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#') continue;
      Json call;
      if (!Json::Parse(line, &call)) {
        std::fprintf(stderr, "bad script line: %s\n", line.c_str());
        return 2;
      }
      const Json out = session.Call(call["tool"].AsString(),
                                    call["args"].IsObject() ? call["args"] : Json(Json::Object{}));
      std::printf("%s %s\n", call["tool"].AsString().c_str(), out.Dump().c_str());
    }
    session.EndSession();
    return 0;
  }

  // MCP over stdio.
  BetaMcp mcp(&session);
  std::string line;
  while (!g_stop && std::getline(std::cin, line)) {
    const std::string reply = mcp.Handle(line);
    if (reply.empty()) continue;
    std::cout << reply << "\n" << std::flush;
  }
  session.EndSession();
  return 0;
}
