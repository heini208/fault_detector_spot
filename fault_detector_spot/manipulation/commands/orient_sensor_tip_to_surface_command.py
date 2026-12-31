"""Behavior-tree command for orienting the tip to its measured target."""

from fault_detector_spot.application.behaviour_tree.commands.execution_command import (
    ExecutionCommand,
)
from fault_detector_spot.manipulation.commands.probe_validation import (
    require_motion_sensor_id,
)


class OrientSensorTipToSurfaceCommand(ExecutionCommand):
    """Carry attachment identity for current-pose surface discovery/alignment."""

    def __init__(
        self,
        command_id,
        stamp,
        motion_sensor_id: str,
        request_id: str = "",
    ):
        super().__init__(command_id, stamp, request_id=request_id)
        sensor_id = require_motion_sensor_id(motion_sensor_id, "Sensor tip orientation")
        self.motion_sensor_id = sensor_id


__all__ = ["OrientSensorTipToSurfaceCommand"]
