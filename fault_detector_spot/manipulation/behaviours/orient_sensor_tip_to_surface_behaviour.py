"""Behavior-tree adapter for measured sensor-tip surface orientation."""

import time

from py_trees.common import Status

from fault_detector_spot.manipulation.arm_movement_result import (
    ArmMovementOutcome,
)
from fault_detector_spot.manipulation.behaviours.probe_execution_behaviour import (
    ProbeExecutionBehaviour,
)
from fault_detector_spot.manipulation.commands.orient_sensor_tip_to_surface_command import (
    OrientSensorTipToSurfaceCommand,
)
from fault_detector_spot.manipulation.measure_sensor_tip_distance_execution import (
    MeasureSensorTipDistanceConfig,
)
from fault_detector_spot.manipulation.orient_sensor_tip_to_surface_execution import (
    OrientSensorTipToSurfaceExecution,
)


class OrientSensorTipToSurfaceBehaviour(ProbeExecutionBehaviour):
    """Orchestrate measurement and tip orientation through shared execution."""

    COMMAND_TYPE = OrientSensorTipToSurfaceCommand
    CONFIG_TYPE = MeasureSensorTipDistanceConfig
    EXECUTION_TYPE = OrientSensorTipToSurfaceExecution
    EXECUTION_LABEL = "Sensor-tip orientation"

    def __init__(
        self,
        name: str = "OrientSensorTipToSurfaceBehaviour",
        robot_name=None,
        robot_command_resources=None,
        surface_source=None,
        config=None,
        monotonic_clock=time.monotonic,
    ):
        super().__init__(
            name,
            robot_name=robot_name,
            robot_command_resources=robot_command_resources,
            surface_source=surface_source,
            config=config,
            monotonic_clock=monotonic_clock,
        )

    def _apply_execution_result(self, update) -> Status:
        self.feedback_message = update.detail
        self._command.execution_feedback_message = self.feedback_message
        if update.outcome is ArmMovementOutcome.RUNNING:
            return Status.RUNNING

        if update.outcome is ArmMovementOutcome.SUCCESS:
            return Status.SUCCESS
        return self._fail_workflow(
            self.feedback_message,
            continuation_safe=self._execution.continuation_safe,
        )

    def _fail_workflow(self, detail: str, *, continuation_safe=False) -> Status:
        if self._execution is not None and self._execution.active:
            self._execution.cancel()
            continuation_safe = False
        self._started = False
        status = super()._fail(detail)
        if self._command is not None:
            self._command.continuation_safe = continuation_safe
        return status


__all__ = [
    "OrientSensorTipToSurfaceBehaviour",
    "MeasureSensorTipDistanceConfig",
]
