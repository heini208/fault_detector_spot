"""Verify native Spot ArmStopCommand service execution."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import fault_detector_spot.manipulation.arm_command_builder as command_builder_module
from fault_detector_spot.manipulation.arm_movement_executor import (
    ArmMovementExecutor,
)
from fault_detector_spot.manipulation.arm_movement_result import (
    ArmMovementOutcome,
)


def test_arm_stop_request_converts_native_arm_stop_command(monkeypatch):
    captured = {}

    def capture(source, _target):
        captured["source"] = source

    monkeypatch.setattr(command_builder_module, "convert", capture)
    executor = ArmMovementExecutor(object())

    executor._build_arm_stop_request()

    command = captured["source"]
    assert command.HasField("synchronized_command")
    arm = command.synchronized_command.arm_command
    assert arm.HasField("arm_stop_command")


@pytest.mark.parametrize("success, detail, outcome", [
    (True, "accepted", ArmMovementOutcome.SUCCESS),
    (False, "rejected", ArmMovementOutcome.MOTION_FAILED),
])
def test_arm_stop_waits_for_service_response_then_reports_outcome(success, detail, outcome):
    future = Future()
    client = Mock(spec=["wait_for_service", "call_async"])
    client.wait_for_service.return_value = True
    client.call_async.return_value = future
    executor = ArmMovementExecutor(
        object(),
        arm_stop_service_client=client,
    )

    assert executor._guard_start_arm_stop().outcome is ArmMovementOutcome.RUNNING
    assert executor._guard_poll_arm_stop().outcome is ArmMovementOutcome.RUNNING
    future.set_result(SimpleNamespace(success=success, message=detail))
    finished = executor._guard_poll_arm_stop()

    assert finished.outcome is outcome
    assert finished.detail == detail
    client.wait_for_service.assert_called_once_with(timeout_sec=0.0)
    client.call_async.assert_called_once()
    assert executor._arm_stop_service_future is None
