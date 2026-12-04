"""Contract tests for the system-managed micro-ROS Agent."""

from pathlib import Path


ROOT = Path(__file__).parents[2]


def test_package_declares_micro_ros_agent_runtime_dependency():
    manifest = (ROOT / "package.xml").read_text(encoding="utf-8")

    assert "<exec_depend>micro_ros_agent</exec_depend>" in manifest
