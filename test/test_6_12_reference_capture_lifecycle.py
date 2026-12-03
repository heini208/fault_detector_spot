"""Validate reference-capture shutdown and transport ownership."""

from unittest.mock import Mock

from fault_detector_spot.application.api.application_api_node import (
    ApplicationApiNode,
)
from fault_detector_spot.application.api.probe_reference_capture_api import (
    ProbeReferenceCaptureApi,
)


def test_reference_capture_api_shutdown_stops_work_before_destroying_server():
    events = []
    api = ProbeReferenceCaptureApi.__new__(ProbeReferenceCaptureApi)
    api.capture_coordinator = Mock()
    api._action_server = Mock()
    api.capture_coordinator.close.side_effect = lambda: events.append("capture")
    api._action_server.destroy.side_effect = lambda: events.append("action")
    api.close()
    api.close()
    assert events == ["capture", "action"]


def test_application_api_node_destroy_uses_the_ordered_shutdown_owner():
    node = Mock()
    assert ApplicationApiNode.destroy_node(node) is node.shutdown.return_value
    node.shutdown.assert_called_once_with()
