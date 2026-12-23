#!/usr/bin/env bash
set -euo pipefail

artifact_dir=$(cd "${1:?missing artifact directory}" && pwd)
source_commit=$(git rev-parse HEAD)
test "$source_commit" = "$GITHUB_SHA"
[[ "$GITHUB_RUN_NUMBER" =~ ^[1-9][0-9]*$ ]]
destination=refs/heads/bp-dev-build

(
  cd "$artifact_dir"
  sha256sum -c SHA256SUMS
)
scratch=$(mktemp -d "${RUNNER_TEMP:-/tmp}/bp-publish.XXXXXXXX")
trap 'rm -rf "$scratch"' EXIT
tree="$scratch/tree"
mkdir "$tree"
tar --no-same-owner -xzf "$artifact_dir/bluepilot-agnos-arm64.tar.gz" -C "$tree"
cmp "$artifact_dir/build.json" "$tree/build.json"
jq -e --arg source "$source_commit" '
  .channel == "bp-dev-build" and .architecture == "arm64" and
  .openpilot.git_commit == $source and .openpilot.build_style == "prebuilt"
' "$tree/build.json" >/dev/null
test -f "$tree/prebuilt"
test -x "$tree/launch_openpilot.sh"
test ! -e "$tree/.git"
test ! -e "$tree/.gitmodules"

oversized=$(find "$tree" -type f -size +104857600c -print -quit)
if [[ -n "$oversized" ]]; then
  printf 'Build file exceeds the GitHub 100 MiB limit: %s\n' "${oversized#"$tree/"}" >&2
  exit 1
fi

parents=()
existing=$(git ls-remote --heads origin "$destination")
if [[ -n "$existing" ]]; then
  git fetch --no-tags --depth=1 origin "$destination"
  previous=$(git rev-parse FETCH_HEAD)
  published_run=$(git show -s --format='%(trailers:key=Build-Run,valueonly)' "$previous")
  if [[ "$published_run" =~ ^[1-9][0-9]*$ ]] && (( GITHUB_RUN_NUMBER <= published_run )); then
    printf 'bp-dev-build already has a build from run %s.\n' "$published_run"
    exit 0
  fi
  parents=(-p "$previous")
fi

# Populate a fresh index so deleted files from the previous build cannot carry forward.
export GIT_INDEX_FILE="$scratch/index"
git read-tree --empty
git -c core.sparseCheckout=false --work-tree="$tree" add --force --all
[[ -z "$(git ls-files --stage | sed -n '/^160000 /p')" ]]
snapshot=$(git write-tree)
commit=$(git -c user.name='github-actions[bot]' -c user.email='41898282+github-actions[bot]@users.noreply.github.com' \
  commit-tree "$snapshot" "${parents[@]}" -m "BluePilot ARM64 prebuilt from ${source_commit:0:12}" \
  -m "Source-Commit: $source_commit
Build-Run: $GITHUB_RUN_NUMBER")
git push origin "$commit:$destination"
