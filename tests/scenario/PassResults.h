#pragma once

// Machine-readable per-scenario results of a scenario pass (issue #449):
// scenario_tests / net_scenario_tests write them with --results-json, and the
// gameplay scenario review page shows them as the Local / Network pills.
//
//   {"pass": "local", "results": [{"stem": "...", "file": "...",
//     "status": "pass" | "fail" | "skip", "messages": ["..."]}]}

#include <fstream>
#include <filesystem>
#include <string>
#include <vector>

#include "net/Json.h"

namespace tactics::scenario {

class PassResults {
 public:
  explicit PassResults(std::string pass) : pass_(std::move(pass)) {}

  void Add(const std::filesystem::path& file, const std::string& status,
           const std::vector<std::string>& messages = {}) {
    net::Json row;
    row.Set("stem", file.stem().string());
    row.Set("file", file.generic_string());
    row.Set("status", status);
    net::Json list{net::Json::Array{}};
    for (const std::string& m : messages) list.Push(net::Json(m));
    row.Set("messages", std::move(list));
    rows_.Push(std::move(row));
  }

  // No-op (true) for an empty path, so callers can pass the option through.
  bool Write(const std::string& path) const {
    if (path.empty()) return true;
    net::Json doc;
    doc.Set("pass", pass_);
    doc.Set("results", rows_);
    std::ofstream out(path);
    out << doc.Dump() << "\n";
    return static_cast<bool>(out);
  }

 private:
  std::string pass_;
  net::Json rows_{net::Json::Array{}};
};

// Pulls `--results-json PATH` out of argv (in place) and returns PATH ("" if absent).
inline std::string TakeResultsJsonArg(int* argc, char** argv) {
  std::string path;
  int out = 1;
  for (int i = 1; i < *argc; ++i) {
    if (std::string(argv[i]) == "--results-json" && i + 1 < *argc) {
      path = argv[++i];
    } else {
      argv[out++] = argv[i];
    }
  }
  *argc = out;
  return path;
}

}  // namespace tactics::scenario
