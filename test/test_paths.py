"""Tests for neoracer_ros2_driver/paths.py: the config dir names the NeoRacer package."""

from pathlib import Path
import sys

from neoracer_ros2_driver import paths

ROOT = Path(__file__).resolve().parent.parent


def test_the_share_looked_up_is_the_neoracer_package():
    assert paths.PACKAGE == 'neoracer_ros2_driver'


def test_without_an_installed_share_the_source_tree_is_used(monkeypatch):
    # A None entry in sys.modules makes the import fail, as it does off the
    # car with no ament index, so the source tree's config/ is the answer.
    monkeypatch.setitem(sys.modules, 'ament_index_python.packages', None)
    assert paths.config_dir() == ROOT / 'config'
