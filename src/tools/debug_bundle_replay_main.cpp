// Offline replay of an online game's debug bundle (issue #532):
//
//   tactics_debug_bundle_replay <debug-....json>
//
// Rebuilds the client's map from the bundle (seed, map kind, CTF, or the
// test scene) and applies the server's world log to it in order -- the same
// AcceptWorldChange the client ran -- then prints a summary: how many
// changes applied, the first one that did not and why, what the client
// itself recorded, and whether the map fingerprints of client, server and
// this rebuild agree. Without a server half it replays the world changes the
// client's kept message bodies carry. Exit 0 = every change applied, 1 = a
// change was refused (a desync reproduced), 2 = unreadable bundle.

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "net/DebugBundle.h"

int main(int argc, char** argv) {
  if (argc != 2 || std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h") {
    std::printf("usage: tactics_debug_bundle_replay <debug-bundle.json>\n");
    return argc == 2 ? 0 : 2;
  }
  std::ifstream in(argv[1], std::ios::binary);
  if (!in) {
    std::fprintf(stderr, "cannot read %s\n", argv[1]);
    return 2;
  }
  std::stringstream text;
  text << in.rdbuf();
  tactics::net::Json bundle;
  std::string error;
  if (!tactics::net::ParseDebugBundle(text.str(), &bundle, &error)) {
    std::fprintf(stderr, "%s: %s\n", argv[1], error.c_str());
    return 2;
  }
  const tactics::net::Json& client = bundle["client"];
  const tactics::net::Json& match = client["match"];
  std::printf("bundle %s: game %s, seed %.0f, map '%s', client build %s",
              bundle["created"].AsString().c_str(), match["game"].AsString().c_str(),
              match["seed"].AsNumber(), match["map"].AsString().c_str(),
              client["build"].AsString().c_str());
  if (bundle["server"].IsObject()) {
    std::printf(", server build %s\n", bundle["server"]["build"].AsString().c_str());
  } else {
    std::printf("\nno server half: %s\n", bundle["server_missing"].AsString().c_str());
  }
  const tactics::net::DebugReplayReport report = tactics::net::ReplayDebugBundle(bundle);
  std::printf("%s\n", report.Summary().c_str());
  if (!report.error.empty()) return 2;
  return report.ok ? 0 : 1;
}
