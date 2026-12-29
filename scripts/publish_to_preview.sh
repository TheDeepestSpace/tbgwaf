#!/usr/bin/env bash
# Add files to an existing gh-pages directory without touching the rest of it,
# with a direct push. Only the few remaining direct pushers (beta-tester) use
# this; PR preview and master site publishes go through
# scripts/request_gh_pages_publish.sh + gh-pages-publisher.yml instead, which
# batches pushes so Pages builds can finish (issue #496).
# Usage: [REPLACE_DEST=1] publish_to_preview.sh <dest-dir-on-gh-pages> <source-dir>
# REPLACE_DEST=1 first removes the destination so stale files do not linger.
set -euo pipefail
dest="$1"; src="$2"
git config --global --add safe.directory "$GITHUB_WORKSPACE"
git config user.name "github-actions[bot]"
git config user.email "41898282+github-actions[bot]@users.noreply.github.com"
for attempt in 1 2 3 4 5 6; do
  git fetch --depth=1 origin gh-pages
  rm -rf /tmp/ghp && git worktree prune
  git worktree add -f --detach /tmp/ghp FETCH_HEAD
  [ "${REPLACE_DEST:-}" = 1 ] && rm -rf "/tmp/ghp/$dest"
  mkdir -p "/tmp/ghp/$dest"
  cp -r "$src"/. "/tmp/ghp/$dest"/
  (cd /tmp/ghp && git add -A "$dest" && { git diff --cached --quiet || git commit -qm "Publish $dest ($GITHUB_JOB)"; })
  if (cd /tmp/ghp && git push origin HEAD:gh-pages); then
    # GitHub Pages sites are limited to 1 GB; warn before that breaks deploys.
    bytes="$(git -C /tmp/ghp ls-tree -r -l HEAD | awk '{s += $4} END {print s + 0}')"
    if [ "$bytes" -gt 900000000 ]; then
      echo "::warning::gh-pages is $((bytes / 1000000)) MB; the GitHub Pages limit is 1 GB"
    fi
    exit 0
  fi
  sleep $((attempt * 3))
done
echo "failed to publish after retries" >&2; exit 1
