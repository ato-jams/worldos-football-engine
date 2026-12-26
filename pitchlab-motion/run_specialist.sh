#!/usr/bin/env bash
set -euo pipefail
kind="${1:?collector kind required}"
case "$kind" in
  pose) collector=collect.py ;;
  tracking) collector=collect_tracking.py ;;
  gk) collector=collect_gk.py ;;
  *) exit 2 ;;
esac
worktree="$RUNNER_TEMP/motion-output"
output="$worktree/motion-output-v2"
cache="$RUNNER_TEMP/pitchlab-$kind-cache"
stage="$RUNNER_TEMP/motion-stage"
base="$RUNNER_TEMP/motion-base.json"
refresh() {
  git -C "$worktree" fetch origin refs/heads/pitchlab-motion-output:refs/remotes/origin/pitchlab-motion-output
  git -C "$worktree" reset --hard origin/pitchlab-motion-output
  git -C "$worktree" clean -fd
}
count() {
  python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(len(d["done"])+len(d["rejected"]))' "$1"
}
start=$SECONDS
progress=false
git -C "$worktree" config user.name "github-actions[bot]"
git -C "$worktree" config user.email "41898282+github-actions[bot]@users.noreply.github.com"
for round in 1 2 3 4; do
  echo "::group::$kind cycle $round (up to 10 candidates)"
  refresh
  rm -rf "$stage"
  mkdir -p "$stage"
  cp "$output/index.json" "$base"
  cp "$base" "$stage/index.json"
  before=$(count "$base")
  python3 "pitchlab-motion/$collector" --cache "$cache" --output "$stage" --limit 10
  after=$(count "$stage/index.json")
  if (( after <= before )); then
    echo "No fresh eligible candidates; stop this specialist chain."
    echo "::endgroup::"
    progress=false
    break
  fi
  # Each attempt merges only the staged delta with the latest immutable history.
  # Concurrent winner advances HEAD; no force pushes, no extraction retry.
  saved=false
  for attempt in {1..10}; do
    refresh
    python3 pitchlab-motion/merge_checkpoint.py --base "$base" --stage "$stage" --output "$output"
    git -C "$worktree" add motion-output-v2
    if git -C "$worktree" diff --cached --quiet; then
      saved=true
      break
    fi
    git -C "$worktree" commit -m "Collect public SkillCorner $kind candidates (cycle $round)"
    if git -C "$worktree" push origin HEAD:refs/heads/pitchlab-motion-output; then
      saved=true
      break
    fi
    sleep "$((1 + RANDOM % 3))"
  done
  if [[ "$saved" != true ]]; then
    echo "Failed to publish after 10 attempts" >&2
    exit 1
  fi
  echo "::endgroup::"
  progress=true
  if (( SECONDS - start >= 900 )); then
    break
  fi
done
echo "more=$progress" >> "$GITHUB_OUTPUT"
