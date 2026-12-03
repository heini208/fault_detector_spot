"""Tests for machine-readable command request correlation."""

from types import SimpleNamespace

import pytest

from builtin_interfaces.msg import Time
from fault_detector_msgs.msg import CommandStatus

from fault_detector_spot.application.behaviour_tree.behaviours.command_subscriber import (
    CommandSubscriber,
)
from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.application.commanding.command_request import (
    CommandOrigin,
    CommandRequest,
    RecordingPolicy,
)
from fault_detector_spot.application.commanding.semantic_command import SemanticCommand


class FakeClock:
    def now(self):
        return SimpleNamespace(to_msg=lambda: Time(sec=7, nanosec=11))


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def semantic_request(command_id, client_id, context_id="", origin=None):
    if origin is None:
        origin = CommandOrigin.OPERATIONAL
    recording_policy = (
        RecordingPolicy.EXCLUDE
        if origin is CommandOrigin.PROBE_SETUP
        else RecordingPolicy.INCLUDE_IF_RECORDING_ACTIVE
    )
    return CommandRequest.create(
        command=SemanticCommand(command_id=command_id),
        client_id=client_id,
        context_id=context_id,
        origin=origin,
        recording_policy=recording_policy,
    )



@pytest.mark.parametrize("command_id,origin", [
    (CommandID.STAND_UP, CommandOrigin.OPERATIONAL),
    (CommandID.MOVE_ARM_RELATIVE, CommandOrigin.PROBE_SETUP),
])
def test_request_metadata_reaches_internal_motion(command_id, origin):
    request = semantic_request(
        command_id,
        "probe_ui",
        context_id="probe_setup_8",
        origin=origin,
    )
    subscriber = CommandSubscriber()
    subscriber.blackboard = SimpleNamespace(command_buffer=[])
    subscriber.node = SimpleNamespace(get_clock=lambda: FakeClock())

    subscriber.fire_request(request)

    command, = subscriber.blackboard.command_buffer
    assert command.request_id == request.request_id
    assert command.client_id == "probe_ui"
    assert command.context_id == "probe_setup_8"
    assert command.origin is origin
    assert command.recording_policy is request.recording_policy


def test_empty_request_translation_reports_correlated_failure(monkeypatch):
    request = semantic_request(CommandID.MOVE_ARM_RELATIVE, "operator_ui")
    subscriber = CommandSubscriber()
    subscriber.blackboard = SimpleNamespace(command_buffer=[])
    monkeypatch.setitem(
        subscriber._combination_command_builders, CommandID.MOVE_ARM_RELATIVE, lambda _: []
    )
    subscriber.node = SimpleNamespace(get_clock=lambda: FakeClock())
    subscriber.request_status_publisher = FakePublisher()
    subscriber.pending_msgs = [(Time(), request)]

    subscriber.update()

    result = subscriber.request_status_publisher.messages[0]
    assert result.request_id == request.request_id
    assert result.state == CommandStatus.STATE_FAILED
    assert "no executable" in result.detail
