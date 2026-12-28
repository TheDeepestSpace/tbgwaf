#!/usr/bin/env bash
# Stage a debounced gh-pages publish request (issue #496): copies <src-dir>
# into $RUNNER_TEMP/gh-pages-request/payload and writes manifest.json next to
# it. The calling job then uploads that directory as a
# `gh-pages-request-<channel>` artifact and nudges
# .github/workflows/gh-pages-publisher.yml, which batches every pending
# request into one gh-pages push. Nothing here touches gh-pages directly.
#
# Usage: request_gh_pages_publish.sh <channel> <dest> <src-dir> [--replace]
#   channel    kebab-case request kind; the newest pending request per
#              (channel, dest) supersedes older ones
#   dest       directory on gh-pages ("." = site root, overlay only)
#   --replace  empty <dest> first so stale files do not linger
set -euo pipefail
channel="$1"; dest="$2"; src="$3"; replace=false
[ "${4:-}" = "--replace" ] && replace=true
[[ "$channel" =~ ^[a-z0-9][a-z0-9-]*$ ]] || { echo "bad channel '$channel'" >&2; exit 2; }
[ -d "$src" ] || { echo "source dir '$src' not found" >&2; exit 2; }
out="${RUNNER_TEMP:?}/gh-pages-request"
rm -rf "$out"
mkdir -p "$out/payload"
cp -r "$src"/. "$out/payload/"
jq -n --arg channel "$channel" --arg dest "$dest" \
  --argjson replace "$replace" --argjson requested_at "$(date +%s)" \
  --arg run_id "${GITHUB_RUN_ID:-}" --arg run_attempt "${GITHUB_RUN_ATTEMPT:-}" \
  --arg workflow "${GITHUB_WORKFLOW:-}" --arg job "${GITHUB_JOB:-}" \
  --arg sha "${GITHUB_SHA:-}" '$ARGS.named' > "$out/manifest.json"
echo "staged gh-pages request: channel=$channel dest=$dest replace=$replace" \
  "payload=$(du -sh "$out/payload" | cut -f1)"
