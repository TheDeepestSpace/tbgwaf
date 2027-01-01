#pragma once

#include <atomic>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace tactics::server::log {

// Line-oriented, timestamped logging to stdout (Fly.io captures stdout/stderr
// and serves it through `fly logs`). Silent unless server_main enables it, so
// the library stays quiet inside the unit tests (ERROR lines still go to
// stderr). Every line is also kept in a small in-memory ring (see Recent).
inline std::atomic<bool>& Enabled() {
  static std::atomic<bool> enabled{false};
  return enabled;
}
inline void SetEnabled(bool on) { Enabled() = on; }

// The last kRecentLines lines, kept in memory whether or not stdout logging
// is enabled, so a debug bundle (issue #532) can carry a game's own lines.
constexpr size_t kRecentLines = 5000;
struct Line {
  int64_t ms = 0;     // Wall clock, ms since the epoch.
  std::string text;   // "<stamp> <level> <message>", as printed.
};
inline std::mutex& Mutex() {
  static std::mutex mutex;
  return mutex;
}
inline std::deque<Line>& Recent() {
  static std::deque<Line> lines;
  return lines;
}
// Lines written at or after `sinceMs` that contain any of `needles`
// (a game id, "room <name>:"), oldest first.
inline std::vector<std::string> RecentMatching(const std::vector<std::string>& needles,
                                               int64_t sinceMs = 0) {
  std::vector<std::string> out;
  std::lock_guard<std::mutex> lock(Mutex());
  for (const Line& line : Recent()) {
    if (line.ms < sinceMs) continue;
    for (const std::string& needle : needles) {
      if (!needle.empty() && line.text.find(needle) != std::string::npos) {
        out.push_back(line.text);
        break;
      }
    }
  }
  return out;
}

// Usage: log::Info("room %s started", name.c_str()); level is a short tag.
inline void Write(const char* level, const char* fmt, va_list args) {
  timespec ts{};
  clock_gettime(CLOCK_REALTIME, &ts);
  tm utc{};
  gmtime_r(&ts.tv_sec, &utc);
  char stamp[64];
  std::snprintf(stamp, sizeof stamp, "%04d-%02d-%02dT%02d:%02d:%02d.%03ldZ", utc.tm_year + 1900,
                utc.tm_mon + 1, utc.tm_mday, utc.tm_hour, utc.tm_min, utc.tm_sec,
                ts.tv_nsec / 1000000);
  char line[1024];
  std::vsnprintf(line, sizeof line, fmt, args);
  char full[1200];
  std::snprintf(full, sizeof full, "%s %-5s %s", stamp, level, line);
  std::lock_guard<std::mutex> lock(Mutex());
  Recent().push_back({static_cast<int64_t>(ts.tv_sec) * 1000 + ts.tv_nsec / 1000000, full});
  while (Recent().size() > kRecentLines) Recent().pop_front();
  if (!Enabled()) {
    // Errors still reach stderr when stdout logging is off (tests, tools).
    if (level[0] == 'E') std::fprintf(stderr, "tbgwaf_server: %s\n", line);
    return;
  }
  std::fprintf(stdout, "%s\n", full);
  std::fflush(stdout);
}

#if defined(__GNUC__)
#define TBGWAF_LOG_FMT __attribute__((format(printf, 1, 2)))
#else
#define TBGWAF_LOG_FMT
#endif

TBGWAF_LOG_FMT inline void Info(const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  Write("INFO", fmt, args);
  va_end(args);
}
TBGWAF_LOG_FMT inline void Warn(const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  Write("WARN", fmt, args);
  va_end(args);
}
TBGWAF_LOG_FMT inline void Error(const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  Write("ERROR", fmt, args);
  va_end(args);
}

}  // namespace tactics::server::log
