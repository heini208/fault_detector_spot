"""Shipped and standalone tag sensing agree on raw visibility and freshness."""

from pathlib import Path
from unittest.mock import Mock

import pytest
import yaml

from fault_detector_spot.sensing import tag_observation_node as module


@pytest.mark.parametrize("configured", [False, True], ids=["standalone-defaults", "shipped-yaml"])
def test_tag_sensing_uses_raw_visibility_and_aligned_freshness(monkeypatch, configured):
    path = Path(__file__).parents[2] / "config/tag_sensing.yaml"
    settings = yaml.safe_load(path.read_text())["/**"]["ros__parameters"]
    assert settings["tag_sensing.base_max_age_sec"] == settings["tag_sensing.probe_max_age_sec"] == 3.0
    monkeypatch.setattr(module.Node, "__init__", lambda *_: None)
    monkeypatch.setattr(module.TagObservationNode, "_parameter",
                        lambda self, key, default: settings.get(key, default) if configured else default)
    for name in ("create_subscription", "create_publisher", "create_timer", "get_logger"):
        monkeypatch.setattr(module.TagObservationNode, name, Mock())
    monkeypatch.setattr(module.tf2_ros, "Buffer", Mock())
    monkeypatch.setattr(module.tf2_ros, "TransformListener", Mock())

    node = module.TagObservationNode()

    pattern = node._base_tracker.frame_pattern
    assert pattern.search("fiducial_7").group(1) == "7"
    assert pattern.search("filtered_fiducial_7") is None
    assert node._base_tracker.max_age_sec == 3.0
    node.create_timer.assert_called_once_with(0.05, node._publish_observations)
