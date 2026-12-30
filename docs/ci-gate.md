# CI gate

`ci-gate` (in `ci.yml`) is the single check to require on `master`. It fails unless every pull-request CI job succeeded or was skipped.

- **Jobs in `ci.yml`**: covered by the gate's `needs:`.
- **Jobs in other `pull_request` workflows** (e.g. `pr-preview.yml`): listed under `external` in `.github/ci-gate.json`. After `needs:` pass, the gate polls the Actions API for that workflow's run on the PR head SHA and waits for those jobs. A workflow that didn't run (path filter, fork) is ignored; a run that fails blocks. Jobs are matched by id (`id`, `id (matrix)` or `id / inner`).
- **Not CI** (deploys, cleanup, live/secret-dependent smoke tests): listed under `excluded` with a reason.

`scripts/check_ci_gate.py check` (job `check-ci-gate`) fails if any `pull_request` job is neither gated nor excluded, or if a config entry points at a job that no longer exists.

## Adding a CI job

1. In `ci.yml`: add the job id to `ci-gate`'s `needs:`. Jobs that may be skipped need an `if: ${{ !cancelled() && ... }}` guard.
2. In another workflow triggered by `pull_request`: add `"<file>": ["<job-id>"]` under `external` in `.github/ci-gate.json`.
3. Not a test? Add `"<file>:<job-id>": "<reason>"` under `excluded` instead.
4. Run `python3 scripts/check_ci_gate.py check` and `python3 tests/scripts/test_check_ci_gate.py`.

Owner setup: a `master` ruleset requiring the `ci-gate` status check.
