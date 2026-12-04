"""Probe adapters cancel their execution even before a running tick completes."""

from types import SimpleNamespace

import pytest
from builtin_interfaces.msg import Time
from py_trees.blackboard import Blackboard
from py_trees.common import Status

from fault_detector_spot.manipulation.arm_movement_result import (
    ArmMovementOutcome, ArmMovementUpdate,
)
from fault_detector_spot.manipulation.behaviours.measure_sensor_tip_distance_behaviour import (
    MeasureSensorTipDistanceBehaviour,
)
from fault_detector_spot.manipulation.behaviours.move_close_to_surface_behaviour import (
    MoveCloseToSurfaceBehaviour,
)
from fault_detector_spot.manipulation.behaviours.orient_sensor_tip_to_surface_behaviour import (
    OrientSensorTipToSurfaceBehaviour,
)
from fault_detector_spot.manipulation.commands.measure_sensor_tip_distance_command import (
    MeasureSensorTipDistanceCommand,
)
from fault_detector_spot.manipulation.commands.move_close_to_surface_command import (
    MoveCloseToSurfaceCommand,
)
from fault_detector_spot.manipulation.commands.orient_sensor_tip_to_surface_command import (
    OrientSensorTipToSurfaceCommand,
)
from fault_detector_spot.manipulation.measure_sensor_tip_distance_execution import (
    MeasureSensorTipDistanceConfig, MeasureSensorTipDistanceOutcome,
)
from fault_detector_spot.manipulation.move_close_to_surface_execution import (
    MoveCloseToSurfaceConfig, MoveCloseToSurfaceOutcome,
)


@pytest.fixture(params=["measurement", "orientation", "close_surface"])
def probe_operation(request, monkeypatch):
    if request.param == "measurement":
        behaviour = MeasureSensorTipDistanceBehaviour(config=MeasureSensorTipDistanceConfig())
        command = MeasureSensorTipDistanceCommand("measure", Time())
        running = MeasureSensorTipDistanceOutcome.RUNNING
    elif request.param == "orientation":
        behaviour = OrientSensorTipToSurfaceBehaviour(config=MeasureSensorTipDistanceConfig())
        command = OrientSensorTipToSurfaceCommand("orient", Time(), "tip")
        running = ArmMovementUpdate(ArmMovementOutcome.RUNNING, "Observing")
    else:
        behaviour = MoveCloseToSurfaceBehaviour(config=MoveCloseToSurfaceConfig())
        command = MoveCloseToSurfaceCommand("close", Time(), 0.03)
        running = MoveCloseToSurfaceOutcome.RUNNING
    cancellations = []
    execution = SimpleNamespace(
        active=True, continuation_safe=True, feedback_message="Observing",
        start=lambda _: running, poll=lambda: running,
    )

    def cancel():
        cancellations.append("execution")
        execution.active = False

    execution.cancel = cancel
    behaviour.surface_source = object()
    behaviour.executor = SimpleNamespace(cancel=lambda: pytest.fail("Cancelled arm directly"))
    behaviour._execution = execution
    monkeypatch.setattr(Blackboard, "storage", {"/last_command": command})
    behaviour.initialise()
    return SimpleNamespace(
        behaviour=behaviour, execution=execution, command=command, cancellations=cancellations,
    )


@pytest.mark.parametrize("stop", ["invalidate", "shutdown"])
def test_active_execution_is_cancelled_before_first_running_tick(probe_operation, stop):
    case = probe_operation

    if stop == "invalidate":
        case.behaviour.terminate(Status.INVALID)
    else:
        case.behaviour.shutdown()

    assert case.cancellations == ["execution"]
    assert not case.execution.active


@pytest.mark.parametrize("phase", ["start", "poll"])
def test_execution_exception_cancels_operation_and_revokes_continuation(probe_operation, phase):
    case = probe_operation
    if phase == "poll":
        assert case.behaviour.update() is Status.RUNNING

    def fail(*_args):
        raise RuntimeError("Execution feedback unavailable")

    setattr(case.execution, phase, fail)
    case.command.continuation_safe = True

    assert case.behaviour.update() is Status.FAILURE
    assert case.cancellations == ["execution"]
    assert not case.execution.active
    assert not case.command.continuation_safe
    assert case.behaviour.feedback_message == "Execution feedback unavailable"
    assert case.behaviour.blackboard.command_failure_detail == "Execution feedback unavailable"
