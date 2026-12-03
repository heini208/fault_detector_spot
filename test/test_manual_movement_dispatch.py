"""Manual moves use the shared executor from dispatch through completion or cancel."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from py_trees.common import Status

from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.manipulation.behaviours.arm_goal_behaviour import ArmGoalBehaviour
from fault_detector_spot.manipulation.commands.manipulator_move_relative_command import ManipulatorMoveRelativeCommand
from fault_detector_spot.manipulation.commands.manipulator_to_tag_command import ManipulatorToTagCommand
from fault_detector_spot.navigation.behaviours.base_goal_behaviour import BaseGoalBehaviour
from fault_detector_spot.navigation.behaviours.sit_down_behaviour import SitDownBehaviour
from fault_detector_spot.navigation.behaviours.stand_up_behaviour import StandUpBehaviour
from fault_detector_spot.navigation.commands.base_move_relative_command import BaseMoveRelativeCommand
from fault_detector_spot.navigation.commands.base_to_tag_command import BaseToTagCommand


@pytest.mark.parametrize("action_type, command, owner, operation, kwargs", [
    pytest.param(ArmGoalBehaviour, ManipulatorMoveRelativeCommand(
        CommandID.MOVE_ARM_RELATIVE, Time()), "arm", "relative", {"speed": None}, id="arm-relative"),
    pytest.param(ArmGoalBehaviour, ManipulatorToTagCommand(
        CommandID.MOVE_ARM_TO_TAG, Time(), PoseStamped(), 7), "arm", "tag_probe", {"speed": None}, id="arm-tag"),
    pytest.param(BaseGoalBehaviour, BaseMoveRelativeCommand(
        CommandID.MOVE_BASE_RELATIVE, Time()), "base", "relative", {}, id="base-relative"),
    pytest.param(BaseGoalBehaviour, BaseToTagCommand(
        CommandID.MOVE_BASE_TO_TAG, Time(), PoseStamped(), 7), "base", "tag", {}, id="base-tag"),
    pytest.param(StandUpBehaviour, None, "base", "stand", {}, id="stand"),
    pytest.param(SitDownBehaviour, None, "base", "sit", {}, id="sit"),
])
def test_manual_move_uses_shared_executor_through_completion_and_cancel(
    action_type, command, owner, operation, kwargs,
):
    executor = Mock(spec=[operation, "poll", "cancel"])
    resources = SimpleNamespace(**{f"get_{owner}_movement_executor": Mock(return_value=executor)})
    action = action_type("manual move", robot_command_resources=resources)
    action.blackboard = SimpleNamespace(last_command=command, exists=lambda key: key == "last_command")
    start = getattr(executor, operation)
    start.return_value = SimpleNamespace(outcome=action.RUNNING_OUTCOME, detail="Goal sent")
    executor.poll.return_value = SimpleNamespace(outcome=action.SUCCESS_OUTCOME, detail="Movement complete")

    action.initialise()
    assert action.update() is Status.RUNNING
    start.assert_called_once_with(*(() if command is None else (command,)), **kwargs)
    executor.poll.assert_not_called()
    assert action.feedback_message == "Goal sent"

    assert action.update() is Status.SUCCESS
    assert action.feedback_message == "Movement complete"
    executor.poll.assert_called_once()
    action.terminate(Status.SUCCESS)
    executor.cancel.assert_not_called()

    action.initialise()
    assert action.update() is Status.RUNNING
    action.terminate(Status.INVALID)
    executor.cancel.assert_called_once()
    assert start.call_count == 2
    getattr(resources, f"get_{owner}_movement_executor").assert_called_once_with(
        None, tag_state_source=None, robot_name="",
    )
