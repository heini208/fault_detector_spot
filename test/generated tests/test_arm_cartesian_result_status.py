"""Typed Spot Cartesian arm trajectory result tests."""

from types import SimpleNamespace

import pytest
from spot_msgs.action import RobotCommand

from fault_detector_spot.manipulation.arm_movement_executor import (
    ArmMovementExecutor,
    _ArmOperation,
)
from fault_detector_spot.manipulation.arm_movement_result import (
    ArmMovementOutcome,
)


class Status:

    STATUS_TRAJECTORY_COMPLETE = 2
    STATUS_TRAJECTORY_CANCELLED = 3
    STATUS_TRAJECTORY_STALLED = 4

    def __init__(self, value):
        self.value = value


def action_result(status_value, *, cartesian=True, message=""):
    feedback = SimpleNamespace(
        FEEDBACK_ARM_CARTESIAN_FEEDBACK_SET=3,
        feedback_choice=3 if cartesian else 2,
        arm_cartesian_feedback=SimpleNamespace(
            status=Status(status_value),
        ),
    )
    return SimpleNamespace(
        success=status_value == Status.STATUS_TRAJECTORY_COMPLETE,
        message=message,
        result=SimpleNamespace(
            command=SimpleNamespace(
                synchronized_feedback=SimpleNamespace(
                    arm_command_feedback=SimpleNamespace(
                        feedback=feedback,
                    ),
                ),
            ),
        ),
    )


def executor_shell(operation=_ArmOperation.MOVEMENT):
    executor = object.__new__(ArmMovementExecutor)
    executor._operation = operation
    executor._send_goal_future = object()
    executor._goal_handle = object()
    executor._result_future = object()
    executor._goal_sent_monotonic = 1.0
    executor._result_started_monotonic = 2.0
    return executor


@pytest.mark.parametrize("status,cartesian,expected,description", [
    (Status.STATUS_TRAJECTORY_STALLED, True, ArmMovementOutcome.TRAJECTORY_STALLED, "trajectory stalled"),
    (Status.STATUS_TRAJECTORY_CANCELLED, True, ArmMovementOutcome.TRAJECTORY_CANCELLED, "trajectory cancelled"),
    (Status.STATUS_TRAJECTORY_STALLED, False, ArmMovementOutcome.MOTION_FAILED, None),
])
def test_failure_classifies_cartesian_status_and_preserves_driver_detail(status, cartesian, expected, description):
    result = action_result(status, cartesian=cartesian, message="Driver explanation")
    outcome, detail = executor_shell()._arm_failure_result(result)
    assert outcome is expected
    if description:
        assert description in detail.lower()
        assert result.message in detail
    else:
        assert detail == result.message


def test_guarded_failure_releases_only_goal_lifecycle():
    executor = executor_shell(_ArmOperation.GUARDED_MOVEMENT)
    result = action_result(Status.STATUS_TRAJECTORY_STALLED)

    update = executor._handle_failed_result(result)

    assert update.outcome is ArmMovementOutcome.TRAJECTORY_STALLED
    assert executor._operation == _ArmOperation.GUARDED_MOVEMENT
    assert executor._send_goal_future is None
    assert executor._goal_handle is None
    assert executor._result_future is None
    assert executor._goal_sent_monotonic is None
    assert executor._result_started_monotonic is None


@pytest.mark.parametrize("message", ["", "Command rejected by driver"])
def test_empty_feedback_preserves_driver_error_or_explains_missing_feedback(message):
    result = RobotCommand.Result(message=message)
    outcome, detail = executor_shell()._arm_failure_result(result)
    assert outcome is ArmMovementOutcome.MOTION_FAILED
    if message:
        assert detail == message
    else:
        assert "without feedback or an error message" in detail
        assert "spot_driver logs" in detail
        assert "bosdyn_api_msgs" not in detail
