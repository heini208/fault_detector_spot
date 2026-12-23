"""Tests for robot battery status publishing and presentation."""

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt5.QtWidgets import QLabel, QPushButton, QWidget
from spot_msgs.msg import PowerState
from std_msgs.msg import Float32

from fault_detector_spot.sensing.battery_monitor import BatteryMonitor
from fault_detector_spot.ui.shared.status_overview_panel import (
    StatusOverviewPanel,
)
from qt_test_support import application
from runtime_test_support import FakePublisher


class FakeNode:
    def __init__(self):
        self.subscription_args = None

    def create_publisher(self, *args):
        return FakePublisher()

    def create_subscription(self, *args):
        self.subscription_args = args
        return object()


def make_status_panel(parent=None):
    return StatusOverviewPanel(
        QLabel("Status: Connected"),
        QLabel("Command: IDLE"),
        QLabel("Navigation: OFF"),
        QLabel("Visible tags: []"),
        QLabel("Buffer: []"),
        QLabel("●"),
        QLabel("No sensor"),
        QPushButton("✓"),
        QLabel("●"),
        QPushButton("Record"),
        QPushButton("Folder"),
        QLabel("●"),
        QLabel("Unknown"),
        QLabel("●"),
        QPushButton("192.0.2.10:8888"),
        QPushButton("Copy"),
        QPushButton("EMERGENCY STOP"),
        parent,
    )


def test_battery_percentage_is_published_only_when_value_changes():
    behavior = BatteryMonitor(FakeNode())

    power_state = PowerState()
    power_state.locomotion_charge_percentage = 63.4
    behavior._process_power_state(power_state)


    behavior._process_power_state(power_state)
    messages = behavior.publisher.messages
    assert len(messages) == 1
    assert messages[0].data == pytest.approx(63.4)


def test_battery_percentage_is_clamped_to_valid_display_range():
    behavior = BatteryMonitor(FakeNode())
    power_state = PowerState()
    power_state.locomotion_charge_percentage = 105.0

    behavior._process_power_state(power_state)

    assert behavior.last_percentage == 100.0


def test_battery_subscription_updates_visible_percentage(application):
    parent = QWidget()
    parent.node = FakeNode()
    panel = make_status_panel(parent)
    try:
        message_type, topic, receive, _qos = parent.node.subscription_args
        assert message_type is Float32
        assert topic == "fault_detector/state/battery_percentage"
        receive(Float32(data=63.6))
        assert panel.battery_label.text() == "Battery: 64%"
    finally:
        panel._recording_style_timer.stop()
        parent.close()
        parent.deleteLater()
        application.processEvents()
