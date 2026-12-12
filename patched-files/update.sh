#!/usr/bin/env bash
# Rebuild this folder from the two patches in omx_ball_catch/omx-github-handoff.
# The patches stay the source of truth; this folder is a readable copy of their result.
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
handoff="$here/../omx_ball_catch/omx-github-handoff"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

# name, upstream URL, pinned base commit, patch file
repos=(
    "open_manipulator https://github.com/ROBOTIS-GIT/open_manipulator 1938884 omx-launch.patch"
    "physical_ai_tools https://github.com/ROBOTIS-GIT/physical_ai_tools 83f8261 physical-ai-fastdds.patch"
)

for entry in "${repos[@]}"; do
    read -r name url commit patch <<< "$entry"
    git clone --quiet --filter=blob:none --no-checkout "$url" "$work/$name"
    git -C "$work/$name" checkout --quiet "$commit"
    git -C "$work/$name" apply "$handoff/$patch"
    rm -rf "${here:?}/$name"
    # Copy only the files the patch adds or changes.
    git -C "$work/$name" apply --numstat "$handoff/$patch" | cut -f3 | while read -r file; do
        mkdir -p "$here/$name/$(dirname "$file")"
        cp "$work/$name/$file" "$here/$name/$file"
    done
    printf '%s: %s files from %s\n' "$name" \
        "$(git -C "$work/$name" apply --numstat "$handoff/$patch" | wc -l)" "$patch"
done
