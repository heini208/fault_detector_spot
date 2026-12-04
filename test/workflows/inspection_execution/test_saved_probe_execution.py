"""Saved-point execution sequences with execution and acquisition test doubles."""

import pytest
from py_trees.common import Status

from fault_detector_msgs.srv import ProbePointExecutionStep
from fault_detector_spot.manipulation.arm_movement_result import (
    ArmMovementOutcome as Outcome,
    ArmMovementUpdate,
)
from workflows.inspection_execution.test_execute_probe_point import action, response, run


def test_success_waits_for_finalization_then_reverses_reached_path_to_safe_pose():
    value = action()
    responses = iter(["starting", "recording", "stopping", "complete"])
    calls = []
    def rpc(operation):
        calls.append(operation)
        assert all(kind == "move" for kind, _ in value.events)
        return response(next(responses))
    value._rpc = rpc
    assert run(value) is Status.SUCCESS
    assert calls == [ProbePointExecutionStep.Request.RECORD] + [ProbePointExecutionStep.Request.POLL] * 3
    assert value.events == [("move", name) for name in ("safe", "a", "b", "aligned", "m", "measure")] + [
        ("restore", name) for name in ("m", "aligned", "b", "a", "safe")]
    assert value.position == "safe"


@pytest.mark.parametrize("failure", [Outcome.CONTACT, Outcome.PLANNING_FAILED,
                                      Outcome.MOTION_FAILED, Outcome.FORCE_STALE,
                                      Outcome.EXECUTION_ERROR])
def test_failed_path_step_recovers_previous_checkpoint_and_resumes_same_step(failure):
    value = action(retries=1)
    value.failures[("move", "b")] = [failure]
    assert run(value) is Status.SUCCESS
    assert value.events[:7] == [("move", "safe"), ("move", "a"), ("move", "b"),
                                ("stop", None), ("restore", "a"), ("move", "b"), ("move", "aligned")]
    assert value._attempt == 1
    assert value.events[-1] == ("restore", "safe")


def test_unconfirmed_stop_prevents_recovery():
    value = action(retries=3)
    value.failures[("move", "safe")] = [Outcome.CONTACT]
    value.executor.confirm_stop.side_effect = None
    value.executor.confirm_stop.return_value = ArmMovementUpdate(Outcome.STOP_UNCONFIRMED, "no stop")
    assert run(value) is Status.FAILURE
    value.executor.restore_probe_checkpoint.assert_not_called()


def test_record_failure_aborts_before_checkpoint_recovery_and_new_recording():
    value = action(retries=1)
    operations = []
    def rpc(operation):
        operations.append(operation)
        if operations == [ProbePointExecutionStep.Request.RECORD]:
            return response("failed", False)
        if operation == ProbePointExecutionStep.Request.ABORT_RECORDING:
            assert all(kind == "move" for kind, _ in value.events)
            return response("aborting", False)
        if operations[-2:] == [ProbePointExecutionStep.Request.ABORT_RECORDING, ProbePointExecutionStep.Request.POLL]:
            return response("failed", True)
        assert value.events[-1] == ("restore", "measure")
        return response()
    value._rpc = rpc
    assert run(value) is Status.SUCCESS
    assert operations == [ProbePointExecutionStep.Request.RECORD, ProbePointExecutionStep.Request.ABORT_RECORDING,
                          ProbePointExecutionStep.Request.POLL, ProbePointExecutionStep.Request.RECORD]
    assert value._attempt == 1
    assert value.events.count(("move", "measure")) == 1


def test_exhausted_recording_failure_backtracks_after_confirmed_acquisition_stop():
    value = action(retries=0)
    value._rpc.side_effect = [response("failed", False), response("failed", True)]
    assert run(value) is Status.FAILURE
    assert value.position == "safe"
    assert value.blackboard.last_command.continuation_safe
    assert value.events[-6:] == [("restore", name) for name in
                                ("measure", "m", "aligned", "b", "a", "safe")]


def test_unconfirmed_sensor_stop_prohibits_retry_and_return():
    value = action(retries=2)
    value._rpc.return_value = response("failed", False)
    assert run(value) is Status.FAILURE
    value.executor.restore_probe_checkpoint.assert_not_called()
    value.executor.confirm_stop.assert_not_called()
    assert not value.blackboard.last_command.continuation_safe


def test_cancellation_stops_active_execution_without_retry():
    value = action(retries=2)
    value.executor.active = True
    value._surface.active = True
    value.terminate(Status.INVALID)
    value.executor.cancel.assert_called()
    value._surface.cancel.assert_called_once()
    assert value._attempt == 0
