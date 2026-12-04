"""Behavior-tree adapter for close-surface execution."""

import time

from py_trees.common import Status

from fault_detector_spot.manipulation.behaviours.probe_execution_behaviour import (
    ProbeExecutionBehaviour,
)
from fault_detector_spot.manipulation.commands.move_close_to_surface_command import (
    MoveCloseToSurfaceCommand,
)
from fault_detector_spot.manipulation.move_close_to_surface_execution import (
    CONTACT_MODE_PLANNING_DISTANCE_M,
    MAX_CARTESIAN_CONTACT_MOVES,
    MAX_CARTESIAN_STANDOFF_MOVES,
    MoveCloseToSurfaceConfig,
    MoveCloseToSurfaceExecution,
    MoveCloseToSurfaceOutcome,
)


class MoveCloseToSurfaceBehaviour(ProbeExecutionBehaviour):
    """Adapt one close-surface execution to the behavior tree."""

    COMMAND_TYPE = MoveCloseToSurfaceCommand
    CONFIG_TYPE = MoveCloseToSurfaceConfig
    EXECUTION_TYPE = MoveCloseToSurfaceExecution
    EXECUTION_LABEL = "Close-surface"

    def __init__(
        self,
        name: str = "MoveCloseToSurfaceBehaviour",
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
        if outcome is MoveCloseToSurfaceOutcome.RUNNING:
            return Status.RUNNING

        if outcome is MoveCloseToSurfaceOutcome.SUCCESS:
            return Status.SUCCESS
        return self._fail_workflow(self.feedback_message)

    def _fail_workflow(self, detail: str) -> Status:
        if self._execution is not None and self._execution.active:
            self._execution.cancel()
        self._started = False
        return super()._fail(detail)


__all__ = [
    "CONTACT_MODE_PLANNING_DISTANCE_M",
    "MAX_CARTESIAN_CONTACT_MOVES",
    "MAX_CARTESIAN_STANDOFF_MOVES",
    "MoveCloseToSurfaceBehaviour",
    "MoveCloseToSurfaceConfig",
]
