#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
fetch() {
    local dst="$1" remote="$2" commit="$3"
    if [[ -d "$dst/.git" ]]; then
        if [[ "$(git -C "$dst" remote get-url origin)" != "$remote" || -n "$(git -C "$dst" status --porcelain -uno)" ]]; then
            printf 'Vendor checkout differs from the pinned version: %s\n' "$dst" >&2
            return 1
        fi
        if [[ "$(git -C "$dst" rev-parse HEAD)" != "$commit" ]]; then
            git -C "$dst" fetch --quiet --depth=1 origin "$commit"
            git -C "$dst" checkout --quiet --detach "$commit"
        fi
        return
    fi
    local stage
    stage="$(mktemp -d "${dst%/*}/.vendor.XXXXXXXX")"
    if git -C "$stage" init --quiet &&
        git -C "$stage" remote add origin "$remote" &&
        git -C "$stage" fetch --quiet --depth=1 origin "$commit" &&
        git -C "$stage" checkout --quiet --detach "$commit"; then
        mv -T "$stage" "$dst"
    else
        printf 'Download failed: %s at %s\n' "$remote" "$commit" >&2
        return 1
    fi
}
mkdir -p "$root/vendor" "$root/src"
touch "$root/vendor/COLCON_IGNORE"
fetch "$root/vendor/pyAgxArm" 'https://github.com/agilexrobotics/pyAgxArm.git' d90e234ba8e408cfa964b38aa9120b3131fc9f85
fetch "$root/src/agx_arm_ros" 'https://github.com/agilexrobotics/agx_arm_ros.git' 286633e0d2edb038ee3a1047d9feb7f614a1c076
git -C "$root/src/agx_arm_ros" submodule update --init --recursive --depth=1
