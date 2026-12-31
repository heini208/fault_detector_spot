"""Behavior-tree command for orienting the active probe to a surface."""

from fault_detector_spot.application.behaviour_tree.commands.execution_command import (
    ExecutionCommand,
)
from fault_detector_spot.manipulation.commands.probe_validation import (
    require_motion_sensor_id,
)


class OrientToSurfaceCommand(ExecutionCommand):
    """Carry the active motion sensor used for surface orientation."""

    def __init__(
        self,
        command_id,
        stamp,
        motion_sensor_id: str,
        request_id: str = "",
    ):
        super().__init__(command_id, stamp, request_id=request_id)
        sensor_id = require_motion_sensor_id(motion_sensor_id, "Orient-to-surface command")
        self.motion_sensor_id = sensor_id


__all__ = ["OrientToSurfaceCommand"]
