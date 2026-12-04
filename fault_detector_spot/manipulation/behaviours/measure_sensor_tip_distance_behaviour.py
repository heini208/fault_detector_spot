"""Behavior-tree adapter for sensor-tip distance execution."""

import time

from py_trees.common import Status

from fault_detector_spot.manipulation.behaviours.probe_execution_behaviour import (
    ProbeExecutionBehaviour,
)
from fault_detector_spot.manipulation.commands.measure_sensor_tip_distance_command import (
    MeasureSensorTipDistanceCommand,
)
from fault_detector_spot.manipulation.measure_sensor_tip_distance_execution import (
    MeasureSensorTipDistanceConfig,
    MeasureSensorTipDistanceExecution,
    MeasureSensorTipDistanceOutcome,
)


class MeasureSensorTipDistanceBehaviour(ProbeExecutionBehaviour):
    """Adapt one sensor-tip distance execution to the behavior tree."""

    COMMAND_TYPE = MeasureSensorTipDistanceCommand
    CONFIG_TYPE = MeasureSensorTipDistanceConfig
    EXECUTION_TYPE = MeasureSensorTipDistanceExecution
    EXECUTION_LABEL = "Sensor-tip distance"

    def __init__(
        self,
        name: str = "MeasureSensorTipDistanceBehaviour",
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

    def _apply_execution_result(self, outcome) -> Status:
        self.feedback_message = self._execution.feedback_message
        self._command.execution_feedback_message = self.feedback_message
        if outcome is MeasureSensorTipDistanceOutcome.RUNNING:
            return Status.RUNNING

        if outcome is MeasureSensorTipDistanceOutcome.SUCCESS:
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
    "MeasureSensorTipDistanceBehaviour",
    "MeasureSensorTipDistanceConfig",
]
