"""Tests for persistent runtime storage composition."""

from pathlib import Path

from fault_detector_spot.shared.persistence import runtime_paths


def test_runtime_paths_default_under_ros_home(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_HOME", str(tmp_path))

    assert runtime_paths.default_map_root() == (
        tmp_path / "fault_detector_spot" / "maps"
    )
    assert runtime_paths.default_recording_root() == (
        tmp_path / "fault_detector_spot" / "recordings"
    )


def test_runtime_paths_default_to_dot_ros(monkeypatch, tmp_path):
    monkeypatch.delenv("ROS_HOME", raising=False)
    monkeypatch.setattr(Path, "home", lambda: tmp_path)

    assert runtime_paths.ros_home() == tmp_path / ".ros"
