# CI gate

`ci-gate` (in `ci.yml`) is the single check to require on `master`. It fails unless every pull-request CI job succeeded or was skipped.

- **Jobs in `ci.yml`**: covered by the gate's `needs:`, including the PR preview build/record jobs (`dev_image`, `build_runner`, `plan_scenarios`, `scenario_shard`, `integration_video`, `build_preview`, `performance`). The gate finishes seconds after the last of them.
- **Not CI** (the `preview`/`publish_*` Pages deploys in `ci.yml`, other deploys, cleanup, live/secret-dependent smoke tests): listed under `excluded` in `.github/ci-gate.json` with a reason.
- **Other `pull_request` workflows**: can only be excluded. `needs:` can't reach across workflows, so a job that should gate a PR belongs in `ci.yml`.

`scripts/check_ci_gate.py check` (job `check-ci-gate`) fails if any `pull_request` job is neither gated nor excluded, or if a config entry points at a job that no longer exists.

## Adding a CI job

1. Add it to `ci.yml` and its id to `ci-gate`'s `needs:`. Jobs that may be skipped need an `if: ${{ !cancelled() && ... }}` guard (or an `if:` whose implicit `success()` skipping is intended).
2. Not a test? Add `"<file>:<job-id>": "<reason>"` under `excluded` instead.
3. Run `python3 scripts/check_ci_gate.py check` and `python3 tests/scripts/test_check_ci_gate.py`.

Owner setup: a `master` ruleset requiring the `ci-gate` status check (unchanged by #550: same check name, same workflow).
