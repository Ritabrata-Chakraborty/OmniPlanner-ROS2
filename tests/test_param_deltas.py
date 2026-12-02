"""Tests for the parameter-delta check and YAML override helpers."""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import check_param_deltas as Check  # noqa: E402
import run_demo  # noqa: E402

SAMPLE = """/**:
  ros__parameters:
    PlanningParams:
      v_max:            1.0 # max velocity m/s
      yaw_rate_max:     0.9
    other:
      v_max: 5.0
"""


def test_config_matches_documented_deltas():
    deltas = Check.effective_deltas()
    assert Check.undocumented(deltas, Check.documented_deltas()) == []


def test_set_yaml_value_changes_only_target():
    out = run_demo.set_yaml_value(SAMPLE, "PlanningParams.v_max", 2.0)
    assert "v_max: 2.0 # max velocity m/s" in out
    assert "yaw_rate_max:     0.9" in out
    assert "v_max: 5.0" in out


def test_unknown_key_is_rejected(monkeypatch):
    monkeypatch.setattr(run_demo.Config, "PARAM_OVERRIDES",
                        {"gbplanner_config.yaml": {"PlanningParams.no_such_key": 1.0}})
    try:
        Check.effective_deltas()
    except SystemExit as error:
        assert "does not exist upstream" in str(error)
    else:
        raise AssertionError("unknown key accepted")


def test_override_is_a_delta_and_undocumented(monkeypatch):
    monkeypatch.setattr(run_demo.Config, "UAV_V_MAX_XY_MPS", 1.5)
    deltas = Check.effective_deltas()
    keys = {(d["file"], d["key"]) for d in deltas}
    assert ("uav_path_follower.yaml", "v_max_xy") in keys
    assert ("gbplanner_config.yaml", "PlanningParams.v_max") in keys
    assert Check.undocumented(deltas, []) == deltas


def test_override_equal_to_upstream_is_no_delta(monkeypatch):
    for name in run_demo.UAV_KEY_MAP:
        monkeypatch.setattr(run_demo.Config, name, None)
    monkeypatch.setattr(run_demo.Config, "PARAM_OVERRIDES",
                        {"uav_path_follower.yaml": {"v_max_z": 1.0}})
    assert Check.effective_deltas() == []


def test_wrong_type_is_rejected(monkeypatch):
    monkeypatch.setattr(run_demo.Config, "PARAM_OVERRIDES",
                        {"uav_path_follower.yaml": {"v_max_z": 2}})
    try:
        Check.effective_deltas()
    except SystemExit as error:
        assert "type" in str(error)
    else:
        raise AssertionError("int accepted for a double parameter")
