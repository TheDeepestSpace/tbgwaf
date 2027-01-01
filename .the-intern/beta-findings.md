# Beta tester L1: findings log

One line per distinct finding of the `beta-tester-l1` job (the signature is
the dedup key; the job skips anything already listed):
`| date | signature | kind | title | issue or needs-triage |`

Tool note: `act {step}` ignores `then: true` (reports ok but replaces the
plan); build chains with `raw`.

| date | signature | kind | title | route |
|---|---|---|---|---|
| 2026-12-28 | `exploit-badfe4514a9d` | exploit | Move validation leaks hidden enemy positions and uncommitted enemy plans through fog | needs triage |
| 2026-12-28 | `exploit-bf097667187a` | exploit | Move facing beyond float range (1e300) leaves the figure with a NaN yaw: blind, and sent to clients as 0 | needs triage |
| 2026-12-31 | `exploit-0e3d9100c652` | exploit | Online players can send debug grenade/bomb messages and wipe out the unseen enemy squad in round 1 | needs triage |
| 2026-12-31 | `exploit-f817a70d991c` | exploit | Server acks commit while planned moves overlap; the round silently never runs, so one client can freeze the match | needs triage |
| 2027-01-01 | `exploit-80a92fa61cfe` | exploit | Duplicate of `exploit-f817a70d991c` (commit accepted with overlapping moves, round never runs) | needs triage |
