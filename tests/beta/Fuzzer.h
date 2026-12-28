#pragma once

// Beta tester, level 0 (issue #458): building blocks of the no-LLM game
// fuzzer (tests/beta/beta_fuzzer_main.cpp) that are worth unit-testing on
// their own (tests/beta_fuzzer_tests.cpp): the YAML form of a fuzzed script
// step, the delta-debugging shrinker, and the finding signature used to
// dedup auto-filed issues.

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "scenario/Scenario.h"

namespace tactics::beta {

// 64-bit FNV-1a, hex. Stable across builds/platforms (signatures are
// compared run to run).
uint64_t Fnv1a(const std::string& text);
std::string Hex16(uint64_t value);

// One script step as a single flow-style YAML list item ("- {action: ...}")
// in the tests/scenarios format. Floats round-trip exactly (%.9g).
std::string StepToYaml(const scenario::ScenarioAction& action);

// Reduces `steps` to a (1-)minimal subsequence for which `stillFails` holds,
// by delta debugging (Zeller's ddmin, complement form). `stillFails(steps)`
// must already hold on entry; it is never called with the full input again.
// Stops after `maxEvaluations` predicate calls (the result is then reduced
// as far as it got). `evaluations`, if set, receives the number of calls.
std::vector<std::string> ShrinkSteps(std::vector<std::string> steps,
                                     const std::function<bool(const std::vector<std::string>&)>& stillFails,
                                     int maxEvaluations, int* evaluations = nullptr);

// The `pass` step for the same actor as `step` (a flow-style YAML step
// line), or "" when the step is already a pass or has no actor (commit,
// new_game, wait, ...).
std::string PassFor(const std::string& step);

// Second shrinking phase: replaces each remaining action with a plain
// `pass` by the same figure whenever the failure survives that, so the
// repro keeps only the actions that matter (every living figure still
// needs *a* plan for the round to commit). Same budget rules as ShrinkSteps.
std::vector<std::string> SimplifySteps(std::vector<std::string> steps,
                                       const std::function<bool(const std::vector<std::string>&)>& stillFails,
                                       int maxEvaluations, int* evaluations = nullptr);

// ---- Finding signatures ----

// What a finding is keyed on: the violated invariant ("crash", "hang",
// "replay-divergence", "desync", "no-floating", "rule", ...), a short
// category within it (signal name, failing rule, diverging action type),
// and for crashes the top normalised stack frames.
struct FindingKey {
  std::string invariant;
  std::string category;
  std::vector<std::string> frames;
};

// Demangled, argument- and offset-free function name of one
// backtrace_symbols() line ("bin(_ZN7tactics9GameLogic6UpdateEf+0x1a) [0x..]"
// -> "tactics::GameLogic::Update"), or "" when the frame carries no symbol
// or is crash-handling noise (libc raise/abort/assert, the signal
// trampoline, the fuzzer's own handler).
std::string NormalizeFrame(const std::string& backtraceLine);

// The first `maxFrames` meaningful frames of a dumped backtrace (lines
// "  #frame <backtrace_symbols line>"), normalised, stopping at the fuzz
// child's entry point BetaChildMain (what lies below it is the forking
// parent's stack, not the failure's).
std::vector<std::string> TopFrames(const std::string& stderrText, size_t maxFrames = 3);

// Normalises free text for keying: digits collapse to '#', so ids,
// coordinates and line numbers don't split one bug into many signatures.
std::string NormalizeText(const std::string& text);

// "<invariant>-<16 hex digits>" over invariant, category and frames.
std::string Signature(const FindingKey& key);

}  // namespace tactics::beta
