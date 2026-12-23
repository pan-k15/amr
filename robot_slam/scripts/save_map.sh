#!/usr/bin/env bash
# Save the current slam_toolbox map (run while mapping.launch.py / bringup mode:=mapping is running).
#
#   ros2 run robot_slam save_map.sh [NAME] [-o DIR]
#
# Writes into DIR (default: robot_slam/maps in the SOURCE tree when the workspace was built with
# --symlink-install, otherwise the installed share/robot_slam/maps):
#   NAME.yaml + NAME.pgm             occupancy grid (nav2 map_saver, for AMCL / map_server / costmaps)
#   NAME.posegraph + NAME.data       serialized pose graph (for localization:=slam_toolbox)
# and symlinks them into the installed share/robot_slam/maps so they are usable without a rebuild.
set -euo pipefail

NAME=warehouse
OUT=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    -o|--output-dir) OUT="$2"; shift 2 ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) NAME="$1"; shift ;;
  esac
done

SHARE_MAPS="$(ros2 pkg prefix robot_slam)/share/robot_slam/maps"
if [[ -z "$OUT" ]]; then
  REAL="$(readlink -f "${BASH_SOURCE[0]}")"            # symlink-install -> src/robot_slam/scripts/save_map.sh
  SRC_PKG="$(cd "$(dirname "$REAL")/.." && pwd)"
  if [[ -f "$SRC_PKG/package.xml" && -d "$SRC_PKG/maps" && "$SRC_PKG" != *"/install/"* ]]; then
    OUT="$SRC_PKG/maps"
  else
    OUT="$SHARE_MAPS"
  fi
fi
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
echo "[save_map] writing $OUT/$NAME.{yaml,pgm,posegraph,data}"

ros2 run nav2_map_server map_saver_cli -f "$OUT/$NAME" \
  --occ 0.65 --free 0.25 --fmt pgm --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0

ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$OUT/$NAME'}" >/dev/null

for ext in yaml pgm posegraph data; do
  [[ -f "$OUT/$NAME.$ext" ]] || { echo "[save_map] ERROR: $OUT/$NAME.$ext missing" >&2; exit 1; }
done

if [[ "$OUT" != "$(cd "$SHARE_MAPS" 2>/dev/null && pwd)" && -d "$SHARE_MAPS" ]]; then
  for ext in yaml pgm posegraph data; do ln -sf "$OUT/$NAME.$ext" "$SHARE_MAPS/$NAME.$ext"; done
  echo "[save_map] linked into $SHARE_MAPS"
fi
echo "[save_map] done"
