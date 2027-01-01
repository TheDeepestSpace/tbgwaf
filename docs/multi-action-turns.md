# Multi-action turns (issue #399)

A figure's turn is an ordered **chain** of actions (move, shoot, peek) that
play back to back inside a **5 s budget**. Single-action turns are a chain of
one, so they behave as before.

## Rules

| Action | Duration |
| --- | --- |
| Move | path move cost / run speed (zipline rides priced at `kZiplineCostFactor`) |
| Peek | fixed `kPeekTotalSeconds` (0.7 out, 1.6 hold, 0.7 back) |
| Shoot | `shots × weapon interval` (bullet *k* leaves *k* intervals in) |
| Throw | fixed `kThrowAnimDuration` (0.8 s); the grenade leaves at the start and flies on its own clock |
| Pass | 0 (ends the chain) |

- The chain starts at t = 0. Each action starts when the previous one ends,
  on exact times rather than ticks, so tick size doesn't change the result.
- **Composition**: an action can be appended while the chain so far ends
  *before* 5 s (`CanAppendAction`). A chain ending exactly at 5.0 s is full.
  A move is clamped to what's left: its frontier/range is
  `remaining × run speed`. A peek or burst is not clamped and may run past
  the mark (an **overrun**).
- **Freeze**: at the 5 s mark the round clock stops exactly (the last tick is
  clamped). Whatever is mid-action freezes in place: mid-stride, leaned out of
  a peek, or gun up mid-burst. It holds that pose through planning. The figure
  is seen and shot like any other pose: a frozen peek's lean is part of
  `SightPosition`/`TorsoAimPosition`/`PeekLeanBounds`, so partial exposure
  counts for FoV and hits.
- **Carry-over**: the frozen remainder, plus any actions that hadn't started,
  becomes `Unit::carry`. It resumes first next round (a peek keeps its beat
  clock, a burst keeps its bullet schedule, a move continues its trimmed
  path) and uses up that much of the new budget. A remainder that doesn't fit
  the next turn carries on into the one after. The budget floors at 0, never
  negative. A figure whose carry fills the whole turn has nothing to plan and
  doesn't block Commit Round (`NeedsPlan`).
- A carried action can't be edited or replanned. New actions go after it.
- **Interruptions**: a figure that dies drops the rest of its chain. A
  chained move planned from a spot the figure never reached (an earlier move
  was cut short, e.g. by a world change) is skipped. A take-cover dive replaces
  the rest of the chain. A chained shot with more actions behind it gets one
  look at its target: if blocked, it is skipped. A final shot waits for its
  gates as before, and if it never opens fire it is dropped, not carried.
- **Grenades across the mark** (issue #513): a throw may be chained anywhere
  in the turn. A grenade still in flight at 5 s hangs frozen in the air
  through planning (snapshots and server frames carry it) and detonates in
  the next round on its fixed flight. The planning preview draws the part
  of the arc, the bounce marks and the blast ring that fall past the mark
  dotted.
- Window aim and wall lean are part of the move. The end facing and pitch
  cost no time of their own.
- Figure overlap (#267/#388): everyone's whole chain is swept on the same
  clock. A move in the slot being planned starts after that figure's carry
  and earlier actions, and the frontier's reach field is offset to match.

## Data

- `Unit::carry`, `Unit::planPrefix` and `Unit::plan` (the last, editable
  action). `PlannedAction::progress` and `PlannedAction::shotsDone` describe
  a carried action's resume point.
- `game/ActionChain.h` holds the shared pricing and helpers (`ChainSeconds`,
  `RemainingBudgetSeconds`, `NeedsPlan`, `ChainPositionAt`, ...) plus the
  text codec.
- `GameLogic::ActiveChain` is the runner. `AdvanceChains` hands over between
  actions, and `CaptureCarry` freezes at the mark.
- Snapshots carry prefix and carry as an optional `chains` trailer, so
  single-action matches keep their historical text and hashes.

## Planning

- Action menu **Then...** (`GameLogic::ChooseThen`, repro op
  `choose_then`) arms an append. The next Move/Shoot/Peek goes after the
  current plan, and Pass/Cancel disarm it. Choosing an action *without* it
  re-plans the whole turn.
- Each squad card (bottom-left squad panel, #425) ends with the figure's
  turn budget: a "x.x / 5 s" readout and a 5 s bar segmented by action, with
  the carried remainder dimmed and hatched, and a playhead while the round
  runs. An overrun wraps onto a second row under the bar (room for it is
  always reserved), hatched in the action's colour, and the readout shows
  "5.0 s +x.x". It isn't styled as a warning: overrunning is a normal
  part of chaining. The action
  menu shows time used. Carried moves are drawn in amber on the map, and
  earlier chained moves in the plan green.
- Scenario YAML: `then: true` on move/shoot/peek/pass steps. Assertions:
  `chain_actions`, `budget_used`, `carry_seconds`, `carry_type`,
  `move_range`, `peeking`, `needs_plan`, `can_commit`.

## Online / Jev

- Wire: `{"t":"move"|"shoot"|"peek",...,"then":[...]}` (up to 8 follow-ups).
  The server validates the whole chain through the same click flow and
  rejects it whole if it doesn't fit. In-page peers' plans
  (`ImportTeamPlans`) are clamped: actions starting at or after 5 s, and
  moves past the remaining range, are dropped.
- `state` messages include an own figure's `carry` so the client prices plans
  the same way the server does. The test `state_dump` also includes the chain
  and peek lean.
- Jev prices moves and bursts against what's left of the turn, so it never
  plans an overrun itself. Figures with a full-turn carry aren't offered to
  it.

## Not done

- No 3D ghost of the *predicted* frozen pose while planning. The HUD's red
  overrun tail shows how much will carry. The actual freeze is the live
  figure holding its pose between rounds.
- Jev plans one action per figure. It respects the budget and carry-over but
  doesn't build chains.

## Tests

`tests/action_chain_tests.cpp` and `tests/scenarios/turn_*.yaml`.
`grenade_chain_move_throw_move.yaml` throws mid-chain (move → throw → move)
and `grenade_chain_next_turn.yaml` throws late enough to blast next turn.
The zipline-queue scenarios now show a rider frozen mid-walk at 5 s that
finishes next round.
