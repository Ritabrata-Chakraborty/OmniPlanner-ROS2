#!/usr/bin/env bash
# Populate external/ from external.repos and prepare the CMU Indoor model; idempotent.
set -euo pipefail

# ── Paths ──────────────────────────────────────────────────────────────────
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EXTERNAL="$REPO_ROOT/external"
CMU_DOWNLOAD="$EXTERNAL/cmu_exploration_env/src/vehicle_simulator/mesh/download_environments.sh"
CMU_MODEL="$REPO_ROOT/maps/cmu_indoor/indoor"

# ── Utilities ──────────────────────────────────────────────────────────────
log() { echo "[setup_external] $*"; }

import_repos() {
  mkdir -p "$EXTERNAL"
  if ! command -v vcs >/dev/null; then
    log "vcstool not found (pip install vcstool); skipping import"
    return
  fi
  log "vcs import external < external.repos (existing clones are left untouched)"
  vcs import --skip-existing "$EXTERNAL" < "$REPO_ROOT/external.repos"
}

check_port_branch() {
  local port="$EXTERNAL/omniplanner"
  if [[ ! -d "$port/.git" ]]; then
    log "ERROR: external/omniplanner is missing"
    return 1
  fi
  if ! git -C "$port" rev-parse --verify --quiet ros2-jazzy >/dev/null; then
    log "WARNING: branch ros2-jazzy is absent. external.repos pins upstream f9904bb (ROS 1)."
    log "         The ROS 2 port is a local-only branch: copy or push it, then check it out."
    return 1
  fi
}

fetch_cmu_model() {
  if [[ -f "$CMU_MODEL/meshes/indoor.dae" ]]; then
    log "CMU indoor model present"
    return
  fi
  if [[ ! -f "$CMU_DOWNLOAD" ]]; then
    log "ERROR: $CMU_DOWNLOAD missing; import external/cmu_exploration_env first"
    return 1
  fi

  # CMU's script writes next to itself, so run a copy in a temporary directory.
  local tmp
  tmp="$(mktemp -d)"
  cp "$CMU_DOWNLOAD" "$tmp/"
  log "downloading CMU environments (Google Drive; needs curl and unzip)"
  if ! bash "$tmp/download_environments.sh" || [[ ! -d "$tmp/indoor" ]]; then
    log "ERROR: download failed. Manual step: fetch the CMU environments zip linked in"
    log "       external/cmu_exploration_env/README.md and copy its indoor/ folder to $CMU_MODEL"
    rm -rf "$tmp"
    return 1
  fi
  mkdir -p "$CMU_MODEL"
  cp -r "$tmp/indoor/." "$CMU_MODEL/"
  rm -rf "$tmp"
}

make_double_sided() {
  log "generating double-sided mesh"
  python3 "$REPO_ROOT/scripts/make_double_sided_mesh.py"
}

# ── Main ───────────────────────────────────────────────────────────────────
main() {
  import_repos
  local status=0
  check_port_branch || status=1
  fetch_cmu_model || status=1
  if [[ -f "$CMU_MODEL/meshes/indoor.dae" ]]; then
    make_double_sided
  fi
  return "$status"
}

main
