#!/bin/bash
# 用额外的 -D 覆盖 include/wall_fusion.h 里的噪声和观测标准差，打一行 SCORE。
set -euo pipefail
root="$(cd "$(dirname "$0")/../../../.." && pwd)"
cc -std=c11 -Wall -Wextra -Werror -O2 -I"$root/include" \
  -o "$root/build/score_fusion" \
  "$@" \
  "$root/.cursor/skills/test-skill/scripts/score_fusion.c" \
  "$root/src/wall_replay.c" \
  "$root/src/wall_fusion.c" \
  "$root/src/wall_fusion_config.c" \
  -lm
"$root/build/score_fusion" "$root/config/wall_fusion.conf"
