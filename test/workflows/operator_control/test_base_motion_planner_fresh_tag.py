"""Validate semantic tag re-planning in BaseMotionPlanner."""

from workflows.operator_control.test_base_movement_executor import ReadyHeight

from copy import deepcopy
import math
from types import SimpleNamespace

import pytest
from geometry_msgs.msg import PoseStamped

from fault_detector_spot.navigation.base_motion_planner import (
    BaseMotionPlanner,
)
from fault_detector_spot.navigation.walking_profile import WalkingProfiles


def observation(x):
    pose = PoseStamped()
    pose.header.frame_id = "odom"
    pose.pose.position.x = float(x)
    pose.pose.orientation.w = 1.0
    return SimpleNamespace(id=7, pose=pose)


def test_tag_replan_rejects_observation_for_another_tag():
    planner = BaseMotionPlanner(object(), WalkingProfiles())
    wrong = observation(1.0)
    wrong.id = 8

    with pytest.raises(ValueError, match="requested tag 7"):
        planner.resolve_tag_observation(real_command(), wrong)


class MovingTF:
    def __init__(self):
        self.yaw = 0.0
        self.x = 0.0
        self.requested_times = []
        self._tf_buffer = SimpleNamespace(can_transform=lambda *args: True)

    def lookup_a_tform_b(self, target, source, transform_time=None, **kwargs):
        from geometry_msgs.msg import TransformStamped
        transform = TransformStamped()
        transform.header.frame_id = target
        # Capture-time body pose was the origin; latest pose has moved.
        yaw = self.yaw if transform_time is None else 0.0
        transform.transform.translation.x = self.x if transform_time is None else 0.0
        transform.transform.rotation.z = math.sin(yaw / 2)
        transform.transform.rotation.w = math.cos(yaw / 2)
        self.requested_times.append(transform_time)
        return transform


def real_command(frame="body"):
    from builtin_interfaces.msg import Time
    from fault_detector_spot.navigation.commands.base_to_tag_command import BaseToTagCommand
    offset = PoseStamped()
    offset.header.frame_id = frame
    offset.pose.position.x = -0.5
    offset.pose.orientation.z = math.sin(math.radians(30) / 2)
    offset.pose.orientation.w = math.cos(math.radians(30) / 2)
    return BaseToTagCommand("test", Time(), observation(1.0).pose, 7, offset)


def test_body_offset_is_frozen_for_subsequent_tag_replans():
    listener = MovingTF()
    planner = BaseMotionPlanner(listener, WalkingProfiles())
    original = real_command()
    original_offset, original_tag = deepcopy(original.offset), deepcopy(original.tag_pose)
    prepared = planner.prepare_tag_request(original)
    prepared_offset, prepared_tag = deepcopy(prepared.offset), deepcopy(prepared.tag_pose)
    first = planner.resolve_tag_observation(prepared, observation(1.0))
    listener.yaw = math.radians(30)
    second = planner.resolve_tag_observation(prepared, observation(1.1))
    assert planner.planar_target(first) == pytest.approx((0.5, 0, math.radians(30)))
    assert planner.planar_target(second) == pytest.approx((0.6, 0, math.radians(30)))
    assert original.offset == original_offset
    assert original.tag_pose == original_tag
    assert prepared.offset == prepared_offset
    assert prepared.tag_pose == prepared_tag


def test_capture_time_tf_is_used_for_body_observation():
    listener = MovingTF()
    listener.x = 0.1
    planner = BaseMotionPlanner(listener, WalkingProfiles())
    tag = observation(1.0)
    tag.pose.header.frame_id = "body"
    tag.pose.header.stamp.sec = 100
    plan = planner.resolve_tag_observation(real_command("odom"), tag)
    assert plan.target.pose.position.x == pytest.approx(0.5)
    assert listener.requested_times[0].nanoseconds == 100_000_000_000


def test_missing_historical_tf_does_not_fall_back_to_latest():
    from tf2_ros import ExtrapolationException
    from fault_detector_spot.shared.geometry.movement_geometry import MovementGeometryUnavailable
    listener = MovingTF()
    def unavailable(*args, **kwargs):
        raise ExtrapolationException("capture outside TF history")
    listener.lookup_a_tform_b = unavailable
    planner = BaseMotionPlanner(listener, WalkingProfiles())
    tag = observation(1.0)
    tag.pose.header.frame_id = "body"
    tag.pose.header.stamp.sec = 100
    with pytest.raises(MovementGeometryUnavailable):
        planner.resolve_tag_observation(real_command("odom"), tag)


def test_executor_retains_frozen_request_after_initial_submission():
    from workflows.operator_control.test_base_goal_corrections import Client
    from workflows.operator_control.test_base_movement_executor import FakePostureStateSource
    from fault_detector_spot.navigation.base_movement_executor import BaseMovementExecutor, BaseMovementOutcome
    from fault_detector_spot.navigation.posture_state_source import PostureState
    listener = MovingTF()
    executor = BaseMovementExecutor(
        listener,
        height_readiness=ReadyHeight(),
        action_client=Client(),
        posture_state_source=FakePostureStateSource(PostureState.STANDING),
        tag_state_source=SimpleNamespace(visible_snapshot=lambda: {7: observation(1.0)}),
    )
    assert executor.tag(real_command()).outcome is BaseMovementOutcome.RUNNING
    listener.yaw = math.radians(30)
    corrected = executor.motion_planner.resolve_tag_observation(
        executor._semantic_tag_command, observation(1.1),
    )
    assert executor.motion_planner.planar_target(corrected) == pytest.approx(
        (0.6, 0, math.radians(30))
    )


def test_selected_tag_zero_yaw_uses_observed_normal_not_latest_tf():
    from scipy.spatial.transform import Rotation
    listener = MovingTF()
    planner = BaseMotionPlanner(listener, WalkingProfiles())
    command = real_command("Tag_7")
    command.offset.pose.orientation.z = 0.0
    command.offset.pose.orientation.w = 1.0
    tag = observation(1.0)
    # A vertical tag whose inward normal points 40 degrees from odom X.
    q = (Rotation.from_euler("z", 40, degrees=True)
         * Rotation.from_euler("y", -90, degrees=True)).as_quat()
    orientation = tag.pose.pose.orientation
    orientation.x, orientation.y, orientation.z, orientation.w = map(float, q)
    plan = planner.resolve_tag_observation(command, tag)
    yaw = math.radians(40)
    assert planner.planar_target(plan) == pytest.approx(
        (1 - 0.5 * math.cos(yaw), -0.5 * math.sin(yaw), yaw)
    )
    assert listener.requested_times == []
    assert command.offset.header.frame_id == "Tag_7"

    # Confirm that the actual SDK command carries the same planar heading.
    from bosdyn.api import robot_command_pb2
    from bosdyn_spot_api_msgs.conversions import convert
    proto = robot_command_pb2.RobotCommand()
    convert(planner.build_goal(plan).command, proto)
    point = proto.synchronized_command.mobility_command.se2_trajectory_request.trajectory.points[0]
    assert point.pose.angle == pytest.approx(yaw)
