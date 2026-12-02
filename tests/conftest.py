"""Make the mission package, the unmodified SPINE sources and local pure-Python deps importable."""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

for path in (ROOT / "src/omniplanner_spine", ROOT / "external/spine/src", ROOT / ".runtime/pydeps",
             ROOT / "scripts", ROOT):
    if path.is_dir() and str(path) not in sys.path:
        sys.path.insert(0, str(path))
