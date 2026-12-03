"""Sensor-head status travels from ROS subscription through Qt to the operator."""

import os
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt5.QtCore import QCoreApplication, QEvent, Qt
from PyQt5.QtWidgets import QApplication, QLabel, QWidget
from fault_detector_msgs.msg import SensorHeadConnectionState

from fault_detector_spot.ui.fault_detector_ui import Fault_Detector_UI
from fault_detector_spot.ui.ros.sensor_head_connection_client import SensorHeadConnectionClient


class _ConnectionControls(QWidget):
    set_sensor_connection_status = Fault_Detector_UI.set_sensor_connection_status
    _refresh_sensor_connection_status = Fault_Detector_UI._refresh_sensor_connection_status
    receive = Fault_Detector_UI._process_sensor_head_connection_state

    def __init__(self):
        super().__init__()
        self.sensor_connection_indicator_label = QLabel("●", self)
        self.sensor_connection_status_label = QLabel("Unknown", self)
        self._sensor_head_connection_state = None


@pytest.fixture(scope="module", autouse=True)
def application():
    return QApplication.instance() or QApplication([])


def test_head_messages_update_feedback_and_freshness_then_release_subscription(application):
    node = Mock()
    client = SensorHeadConnectionClient(node)
    view = _ConnectionControls()
    client.state_changed.connect(view.receive, Qt.QueuedConnection)
    receive = node.create_subscription.call_args.args[2]
    try:
        assert client.is_stale()
        for state, expected_id, connected_ids, text in (
            (SensorHeadConnectionState.STATE_MATCHED, "bmm150_probe", ["bmm150_probe"], "Connected"),
            (SensorHeadConnectionState.STATE_MISMATCH, "thermal_probe", ["bmm150_probe"], "ID mismatch"),
        ):
            message = SensorHeadConnectionState(
                state=state, expected_sensor_id=expected_id,
                connected_sensor_ids=connected_ids, detail=f"Expected {expected_id}",
            )

            receive(message)
            application.processEvents()

            assert client.last_state.connected_sensor_ids == tuple(connected_ids)
            assert client.last_state.expected_sensor_id == expected_id
            assert view.sensor_connection_status_label.text() == text
            assert view.sensor_connection_status_label.toolTip() == message.detail
            assert not client.is_stale(now=client.last_received_at + 2.9)
            assert client.is_stale(now=client.last_received_at + 3.1)
    finally:
        client.destroy()
        client.deleteLater()
        view.close()
        view.deleteLater()
        QCoreApplication.sendPostedEvents(None, QEvent.DeferredDelete)
    node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)
