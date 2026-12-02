"""Tests that every configured map has its world file and that the OmniPlanner worlds match."""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import check_external_pristine as Pristine  # noqa: E402
import config as Config  # noqa: E402


def test_every_map_world_exists():
    for name, entry in Config.MAPS.items():
        assert (ROOT / entry["world"]).is_file(), name


def test_map_entries_are_complete():
    for entry in Config.MAPS.values():
        assert len(entry["spawn_xyz_m"]) == 3
        assert entry["base_config"] in ("cave_exploration", "active_cam_inspection",
                                        "niosh_exploration")


def test_selected_map_is_known():
    assert Config.MAP in Config.MAPS


def test_omniplanner_worlds_match_port():
    assert Pristine.check_worlds() == []
