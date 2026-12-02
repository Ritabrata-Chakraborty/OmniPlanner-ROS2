#!/usr/bin/env bash
# Build the native workspace (.runtime/ws_ros2) from external/ and src/ with bounded parallelism.
set -euo pipefail

# ── Paths ──────────────────────────────────────────────────────────────────
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$REPO_ROOT/.runtime/ws_ros2"
EXTERNAL="$REPO_ROOT/external"

# Workspace sources: path relative to the repository root, linked under its basename.
SOURCES=(
  external/omniplanner/gbplanner
  external/omniplanner/gbplanner_ui
  external/omniplanner/kdtree
  external/omniplanner/map_manager
  external/omniplanner/planner_common
  external/omniplanner/planner_control_interface
  external/omniplanner/planner_msgs
  external/omniplanner/planner_semantic_msgs
  external/omniplanner/sim/gbplanner_gz_sim
  external/omniplanner/sim/gbplanner_gz_control
  external/voxblox
  external/pci_general_ros2
  external/adaptive_obb_ros2
  external/manhole_detector_ros2
  external/mav_comm
  src/omniplanner_cmu
  src/omniplanner_spine
)
TARGETS=(gbplanner gbplanner_ui gbplanner_gz_sim gbplanner_gz_control
         planner_control_interface pci_general omniplanner_cmu omniplanner_spine
         voxblox_rviz_plugin)

# ── Utilities ──────────────────────────────────────────────────────────────
link_sources() {
  mkdir -p "$WS/src"
  local rel
  for rel in "${SOURCES[@]}"; do
    if [[ ! -d "$REPO_ROOT/$rel" ]]; then
      echo "missing source: $REPO_ROOT/$rel (run scripts/setup_external.sh)" >&2
      exit 1
    fi
    ln -sfn "$REPO_ROOT/$rel" "$WS/src/$(basename "$rel")"
  done
}

# ── Main ───────────────────────────────────────────────────────────────────
main() {
  [[ -d "$EXTERNAL/omniplanner" ]] || { echo "external/ is empty: run scripts/setup_external.sh" >&2; exit 1; }
  link_sources
  export MAKEFLAGS="-j2"
  export OMNIPLANNER_WS="$WS"
  export OMNIPLANNER_TARGETS="${TARGETS[*]}"
  exec "$REPO_ROOT/scripts/with_jazzy.sh" bash -c '
    set -e
    # Build against /opt/ros/jazzy only, not a previously installed workspace.
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
    set +u
    source /opt/ros/jazzy/setup.bash
    set -u
    cd "$OMNIPLANNER_WS"
    colcon build --merge-install --parallel-workers 2 --packages-up-to $OMNIPLANNER_TARGETS \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -DBUILD_SHARED_LIBS=ON -Wno-dev
  '
}

main
