#include "beta/Fuzzer.h"

#include <cxxabi.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace tactics::beta {

uint64_t Fnv1a(const std::string& text) {
  uint64_t hash = 14695981039346656037ull;
  for (unsigned char c : text) {
    hash ^= c;
    hash *= 1099511628211ull;
  }
  return hash;
}

std::string Hex16(uint64_t value) {
  char buf[17];
  std::snprintf(buf, sizeof buf, "%016llx", static_cast<unsigned long long>(value));
  return buf;
}

namespace {

std::string Num(float v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.9g", static_cast<double>(v));
  return buf;
}

std::string Vec(const glm::vec3& v) { return "[" + Num(v.x) + ", " + Num(v.y) + ", " + Num(v.z) + "]"; }

}  // namespace

std::string StepToYaml(const scenario::ScenarioAction& a) {
  using K = scenario::ScenarioAction::Kind;
  std::ostringstream out;
  out << "- {action: ";
  const std::string actor = ", actor: " + std::to_string(a.actor);
  switch (a.kind) {
    case K::Commit: out << "commit"; break;
    case K::NewGame: out << "new_game"; break;
    case K::Cancel: out << "cancel" << actor; break;
    case K::Pass: out << "pass" << actor; break;
    case K::Focus: out << "focus" << actor; break;
    case K::BeginMove: out << "begin_move" << actor; break;
    case K::Wait: out << "wait, seconds: " << Num(a.playSeconds); break;
    case K::Move:
      out << "move" << actor << ", destination: " << Vec(a.destination);
      if (!a.waypoints.empty()) {
        out << ", waypoints: [";
        for (size_t i = 0; i < a.waypoints.size(); ++i) out << (i ? ", " : "") << Vec(a.waypoints[i]);
        out << "]";
      }
      if (a.finalFacingDegrees) out << ", final_facing_degrees: " << Num(*a.finalFacingDegrees);
      if (a.finalPitchDegrees) out << ", final_pitch_degrees: " << Num(*a.finalPitchDegrees);
      if (a.expectUnreachable) out << ", expect_unreachable: true";
      break;
    case K::Shoot:
    case K::Aim:
      out << (a.kind == K::Aim ? "aim" : "shoot") << actor;
      if (a.target >= 0) out << ", target: " << a.target;
      else if (a.shootAt) out << ", at: " << Vec(*a.shootAt);
      if (a.shots) out << ", shots: " << *a.shots;
      if (a.expectNoop) out << ", expect_noop: true";
      break;
    case K::Throw:
      out << "throw" << actor << ", at: " << Vec(a.shootAt.value_or(glm::vec3(0.0f)));
      if (a.expectNoop) out << ", expect_noop: true";
      break;
    case K::Peek:
      out << "peek" << actor << ", side: "
          << (a.peekSide == 0 ? "left" : a.peekSide == 1 ? "right" : "over");
      if (a.expectNoop) out << ", expect_noop: true";
      break;
    case K::Bomb:
      out << "bomb, position: " << Vec(a.destination) << ", radius: " << Num(a.bombRadius);
      if (a.bombAt) out << ", at: " << Num(*a.bombAt);
      break;
    case K::TimelineSeek: out << "timeline_seek, tick: " << a.timelineTick; break;
    case K::TimelinePlay: out << "timeline_play, seconds: " << Num(a.playSeconds); break;
    case K::TimelinePause: out << "timeline_pause"; break;
    case K::Camera: out << "camera, zoom: " << Num(a.cameraZoom.value_or(0.0f)); break;
  }
  out << "}";
  return out.str();
}

std::vector<std::string> ShrinkSteps(std::vector<std::string> steps,
                                     const std::function<bool(const std::vector<std::string>&)>& stillFails,
                                     int maxEvaluations, int* evaluations) {
  int evals = 0;
  size_t n = 2;
  while (steps.size() >= 2 && evals < maxEvaluations) {
    const size_t len = steps.size();
    n = std::min(n, len);
    const size_t chunk = (len + n - 1) / n;
    bool reduced = false;
    for (size_t start = 0; start < len && evals < maxEvaluations; start += chunk) {
      std::vector<std::string> complement;
      complement.reserve(len);
      for (size_t i = 0; i < len; ++i) {
        if (i < start || i >= start + chunk) complement.push_back(steps[i]);
      }
      ++evals;
      if (stillFails(complement)) {
        steps = std::move(complement);
        n = std::max<size_t>(n - 1, 2);
        reduced = true;
        break;
      }
    }
    if (!reduced) {
      if (n >= len) break;  // Single-step removals all failed: 1-minimal.
      n = std::min(len, n * 2);
    }
  }
  // A lone remaining step may itself be unnecessary.
  if (steps.size() == 1 && evals < maxEvaluations) {
    ++evals;
    if (stillFails({})) steps.clear();
  }
  if (evaluations) *evaluations = evals;
  return steps;
}

std::string PassFor(const std::string& step) {
  if (step.find("{action: pass,") != std::string::npos) return "";
  const size_t at = step.find(", actor: ");
  if (at == std::string::npos) return "";
  size_t end = at + 9;
  while (end < step.size() && ((step[end] >= '0' && step[end] <= '9') || step[end] == '-')) ++end;
  if (end == at + 9) return "";
  return "- {action: pass, actor: " + step.substr(at + 9, end - at - 9) + "}";
}

std::vector<std::string> SimplifySteps(std::vector<std::string> steps,
                                       const std::function<bool(const std::vector<std::string>&)>& stillFails,
                                       int maxEvaluations, int* evaluations) {
  int evals = 0;
  for (size_t i = 0; i < steps.size() && evals < maxEvaluations; ++i) {
    const std::string pass = PassFor(steps[i]);
    if (pass.empty()) continue;
    std::vector<std::string> candidate = steps;
    candidate[i] = pass;
    ++evals;
    if (stillFails(candidate)) steps = std::move(candidate);
  }
  if (evaluations) *evaluations = evals;
  return steps;
}

std::string NormalizeFrame(const std::string& line) {
  const size_t open = line.find('(');
  if (open == std::string::npos) return "";
  size_t end = line.find_first_of("+)", open + 1);
  if (end == std::string::npos) return "";
  const std::string mangled = line.substr(open + 1, end - open - 1);
  if (mangled.empty()) return "";  // "(+0x42520)": no exported symbol.
  std::string name = mangled;
  int status = 0;
  if (char* demangled = abi::__cxa_demangle(mangled.c_str(), nullptr, nullptr, &status)) {
    if (status == 0) name = demangled;
    std::free(demangled);
  }
  // Drop the argument list: cut at the first '(' outside template brackets.
  int depth = 0;
  for (size_t i = 0; i < name.size(); ++i) {
    if (name[i] == '<') ++depth;
    else if (name[i] == '>') --depth;
    else if (name[i] == '(' && depth == 0 && i > 0) {
      name.resize(i);
      break;
    }
  }
  static const char* kNoise[] = {"raise", "abort", "gsignal", "__assert_fail", "__assert_fail_base",
                                 "__restore_rt", "__pthread_kill_implementation",
                                 "pthread_kill", "__libc_start_main", "__libc_start_call_main",
                                 "_start"};
  for (const char* noise : kNoise) {
    if (name == noise) return "";
  }
  if (name.find("CrashHandler") != std::string::npos) return "";
  return name;
}

std::vector<std::string> TopFrames(const std::string& text, size_t maxFrames) {
  std::vector<std::string> frames;
  std::istringstream in(text);
  std::string line;
  static const std::string kMarker = "#frame ";
  while (frames.size() < maxFrames && std::getline(in, line)) {
    const size_t at = line.find(kMarker);
    if (at == std::string::npos) continue;
    const std::string frame = NormalizeFrame(line.substr(at + kMarker.size()));
    if (frame == "BetaChildMain") break;  // Below: the forking parent's stack.
    if (!frame.empty()) frames.push_back(frame);
  }
  return frames;
}

std::string NormalizeText(const std::string& text) {
  std::string out;
  out.reserve(text.size());
  for (char c : text) {
    const bool digit = c >= '0' && c <= '9';
    if (digit) {
      if (out.empty() || out.back() != '#') out.push_back('#');
    } else if (c == '\n' || c == '\r') {
      out.push_back(' ');
    } else {
      out.push_back(c);
    }
  }
  return out;
}

std::string Signature(const FindingKey& key) {
  std::string text = key.invariant + "\n" + key.category;
  for (const std::string& f : key.frames) text += "\n" + f;
  return key.invariant + "-" + Hex16(Fnv1a(text));
}

}  // namespace tactics::beta
