"""Test that third-party clones are clean at their pinned commits."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import check_external_pristine as Pristine  # noqa: E402


def test_clones_are_pristine():
    assert Pristine.check_clones() == []
