"""Behavior-tree command for measuring distance at the current probe pose."""

from fault_detector_spot.application.behaviour_tree.commands.execution_command import (
    ExecutionCommand,
)
from fault_detector_spot.manipulation.commands.manipulator_to_tag_command import ManipulatorToTagCommand
from fault_detector_spot.manipulation.commands.probe_validation import (
    validate_expected_distance,
)


class MeasureSensorTipDistanceCommand(ExecutionCommand):
    """Measure current distance, optionally checking a saved goal's wall range."""

    def __init__(self, command_id, stamp, expected_distance_m=None, request_id="",
                 return_target: ManipulatorToTagCommand | None = None):
        super().__init__(command_id, stamp, request_id=request_id)
        self.expected_distance_m = validate_expected_distance(expected_distance_m)
        if return_target is not None and not isinstance(return_target, ManipulatorToTagCommand):
            raise TypeError("Observation return target must be a tag-relative probe command")
        self.return_target = return_target


__all__ = ["MeasureSensorTipDistanceCommand"]
