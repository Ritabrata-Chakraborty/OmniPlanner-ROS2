#!/usr/bin/env bash
# Check port config parity, repeat the native planning fixture and run the local root tests, if any.
set -euo pipefail

# ── Paths ──────────────────────────────────────────────────────────────────
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PORT="$REPO_ROOT/external/omniplanner"
FIXTURE_DIR="$REPO_ROOT/.runtime/parity_fixture"

# ── Main ───────────────────────────────────────────────────────────────────
main() {
  export OMNIPLANNER_PORT="$PORT" OMNIPLANNER_FIXTURE_DIR="$FIXTURE_DIR"
  exec "$REPO_ROOT/scripts/with_jazzy.sh" bash -c '
    set -euo pipefail
    cd "$OMNIPLANNER_PORT"
    python3 test/parity/check_config_vs_git.py --quiet-derived --ref f9904bb
    bash test/parity/run_fixture.sh "$OMNIPLANNER_FIXTURE_DIR/build" "$OMNIPLANNER_FIXTURE_DIR/out"
    cd "$OMNIPLANNER_ROOT"
    if [[ -d tests ]]; then
      python3 -m pytest tests -q
    else
      echo "No local tests/: skipping pytest."
    fi
  '
}

main
