"""Tests for correlated, transition-only robot command statuses."""

from enum import Enum
from types import SimpleNamespace

import pytest
from builtin_interfaces.msg import Time
from py_trees.common import Status

from fault_detector_spot.application.behaviour_tree.behaviours.buffer_and_status_publisher import (
    BufferStatusPublisher,
)
from fault_detector_spot.application.commanding.request_identity import new_request_id


class FakePublisher:
    """Record published ROS messages."""

    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class MissingFailureMetadataBlackboard(SimpleNamespace):
    """Match py_trees missing-key semantics for optional failure metadata."""

    def __getattr__(self, name):
        if name in {
            "command_failure_request_id",
            "command_failure_detail",
        }:
            raise KeyError(name)
        raise AttributeError(name)


def behavior(status=Status.SUCCESS, command_id="move_to_tag"):
    """Create a publisher with isolated blackboard data."""
    result = BufferStatusPublisher()
    result.blackboard = SimpleNamespace(
        command_buffer=[],
        command_tree_status=status,
        last_command=SimpleNamespace(
            command_id=command_id,
            request_id=new_request_id(),
        ),
        command_failure_request_id="",
        command_failure_detail="",
    )
    result.node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(
                to_msg=lambda: Time(sec=7, nanosec=11)
            )
        )
    )
    result.structured_status_pub = FakePublisher()
    return result


@pytest.mark.parametrize("permission", ["retry_safe", "continuation_safe"])
def test_skip_permission_does_not_grant_retry_and_permissions_require_failure(permission):
    value = behavior(Status.FAILURE)
    assert not value.get_structured_status_message().retry_safe
    assert not value.get_structured_status_message().continuation_safe
    setattr(value.blackboard.last_command, permission, True)
    status = value.get_structured_status_message()
    assert status.retry_safe is (permission == "retry_safe")
    assert status.continuation_safe  # A retry-safe stop also permits skipping.
    value.blackboard.command_tree_status = Status.SUCCESS
    status = value.get_structured_status_message()
    assert not status.retry_safe and not status.continuation_safe


def test_status_publishes_once_per_correlated_transition_and_serializes_enum_ids():
    class TestCommandID(str, Enum):
        MOVE = "move_to_tag"

    result = behavior(Status.SUCCESS, TestCommandID.MOVE)
    first_id = result.blackboard.last_command.request_id
    assert result.update() == Status.SUCCESS
    assert result.update() == Status.SUCCESS
    assert len(result.structured_status_pub.messages) == 1
    second_id = new_request_id()
    result.blackboard.command_tree_status = Status.RUNNING
    result.blackboard.last_command = SimpleNamespace(command_id="cancel_all", request_id=second_id)
    assert result.update() == Status.SUCCESS
    messages = result.structured_status_pub.messages
    assert [message.command_id for message in messages] == ["move_to_tag", "cancel_all"]
    assert [message.request_id for message in messages] == [first_id, second_id]
    assert [message.state for message in messages] == [messages[0].STATE_SUCCEEDED, messages[0].STATE_STOP_REQUESTED]


def test_internal_success_is_running_until_request_buffer_is_empty():
    result = behavior(Status.SUCCESS, "move_to_tag")
    request_id = result.blackboard.last_command.request_id
    result.blackboard.command_buffer = [
        SimpleNamespace(
            command_id="wait_time",
            request_id=request_id,
        ),
        SimpleNamespace(
            command_id="stow_arm",
            request_id=new_request_id(),
        ),
    ]

    result.update()

    message = result.structured_status_pub.messages[0]
    assert message.state == message.STATE_RUNNING
    assert message.buffered_command_count == 1


@pytest.mark.parametrize("metadata", ["correlated", "other-request", "missing"])
def test_leaf_failure_detail_requires_matching_request_or_uses_generic_failure(metadata):
    result = behavior(Status.FAILURE, "move_close_to_surface")
    if metadata == "missing":
        result.blackboard = MissingFailureMetadataBlackboard(
            command_buffer=[], command_tree_status=Status.FAILURE,
            last_command=result.blackboard.last_command,
        )
    else:
        result.blackboard.command_failure_request_id = (
            result.blackboard.last_command.request_id if metadata == "correlated" else new_request_id()
        )
        result.blackboard.command_failure_detail = "Unable to establish stationary end-effector force baseline"
    assert result.update() == Status.SUCCESS
    message = result.structured_status_pub.messages[0]
    assert message.state == message.STATE_FAILED
    assert message.detail == (
        "move_close_to_surface failed: Unable to establish stationary end-effector force baseline"
        if metadata == "correlated" else "BT execution failed for move_close_to_surface"
    )


def test_measurement_result_and_progress_reach_correlated_status():
    result = behavior(Status.RUNNING, "measure_sensor_tip_distance")
    command = result.blackboard.last_command
    command.execution_feedback_message = "Returning to pre-approach pose"
    result.update()
    assert result.structured_status_pub.messages[-1].detail == (
        "Returning to pre-approach pose"
    )
    result.blackboard.command_tree_status = Status.SUCCESS
    command.execution_feedback_message = "Sensor tip distance: 0.261 m"
    result.update()
    message = result.structured_status_pub.messages[-1]
    assert message.request_id == command.request_id
    assert message.detail == "Sensor tip distance: 0.261 m"


def test_replacement_command_is_published_only_with_failure():
    from fault_detector_spot.application.commanding.command_ids import CommandID
    from fault_detector_spot.application.commanding.semantic_command import SemanticCommand
    from fault_detector_spot.application.ros.semantic_command_adapter import semantic_command_from_message

    value = behavior(Status.FAILURE)
    replacement = SemanticCommand(CommandID.WAIT_TIME, wait_time=3.0)
    value.blackboard.last_command.retry_command = replacement
    message = value.get_structured_status_message()
    assert message.has_retry_command
    assert semantic_command_from_message(message.retry_command) == replacement
    assert not message.retry_safe  # Replacement geometry grants no safety permission.
    value.blackboard.command_tree_status = Status.SUCCESS
    assert not value.get_structured_status_message().has_retry_command
