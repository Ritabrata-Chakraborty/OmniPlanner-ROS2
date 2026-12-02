#!/usr/bin/env bash
# Run a command in native Jazzy with local binary dependencies mounted over the host prefix.
set -euo pipefail

# ── Paths ──────────────────────────────────────────────────────────────────
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export OMNIPLANNER_ROOT="$REPO_ROOT"
WS_INSTALL="$REPO_ROOT/.runtime/ws_ros2/install"

# ── Private mount namespace (no host installs) ─────────────────────────────
if [[ "${OMNIPLANNER_OVERLAY_ACTIVE:-0}" != 1 ]]; then
  # The mission agent runs the user's Claude Code CLI; PATH is reset below.
  OMNIPLANNER_CLAUDE_BIN="$(command -v claude 2>/dev/null || true)"
  export OMNIPLANNER_CLAUDE_BIN
  exec unshare --user --map-root-user --mount bash -c '
    set -euo pipefail
    mount --make-rprivate /
    for prefix in usr opt; do
      local_tree="$OMNIPLANNER_ROOT/.runtime/sysroot/$prefix"
      if [[ -d "$local_tree" ]]; then
        mount -t overlay overlay -o "lowerdir=$local_tree:/$prefix,userxattr" "/$prefix"
      fi
    done
    export OMNIPLANNER_OVERLAY_ACTIVE=1
    exec "$OMNIPLANNER_ROOT/scripts/with_jazzy.sh" "$@"
  ' bash "$@"
fi

# ── Environment ────────────────────────────────────────────────────────────
# Keep other workspaces out of the dependency and Python search paths.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
unset LD_LIBRARY_PATH ROS_PACKAGE_PATH
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"

ROS_DOMAIN_ID="$(cd "$REPO_ROOT" && python3 -c 'import config as Config; print(Config.ROS_DOMAIN_ID)')"
export ROS_DOMAIN_ID

set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "$WS_INSTALL/local_setup.bash" ]]; then
  source "$WS_INSTALL/local_setup.bash"
fi
set -u
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"

# Pure-Python extras: networkx (.runtime/pydeps) and the unmodified SPINE sources.
export PYTHONPATH="$REPO_ROOT/.runtime/pydeps:$REPO_ROOT/external/spine/src${PYTHONPATH:+:$PYTHONPATH}"

# Gazebo model:// lookups: cave tiles (subt_cave_sim) and the CMU indoor model.
resource_path="$REPO_ROOT/external/subt_cave_sim/models:$REPO_ROOT/maps/cmu_indoor"
export GZ_SIM_RESOURCE_PATH="$resource_path${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

exec "$@"
