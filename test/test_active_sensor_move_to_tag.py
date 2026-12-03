"""Regression tests for active sensor geometry in tag-relative arm motion."""

import math

import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped

from fault_detector_spot.application.commanding.command_ids import (
    CommandID,
)
from fault_detector_spot.shared.geometry.movement_frames import (
    OrientationModes,
)
from fault_detector_spot.shared.geometry.movement_geometry import (
    MovementGeometryResolver,
)
from fault_detector_spot.manipulation.commands.manipulator_to_tag_command import (
    ManipulatorToTagCommand,
)


class FakeTransformer:
    """Return fixed body and tag transforms."""

    def __init__(self):
        self.calls = []

    def lookup_a_tform_b(self, frame_a, frame_b, timeout_sec=0.0):
        self.calls.append((frame_a, frame_b))
        assert timeout_sec == 0.0
        if frame_a == "body" and frame_b == "body":
            transform = TransformStamped()
            transform.header.frame_id = "body"
            transform.child_frame_id = "body"
            transform.transform.rotation.w = 1.0
            return transform
        if frame_a == "body" and frame_b == "tag36h11:7":
            transform = TransformStamped()
            transform.header.frame_id = "body"
            transform.child_frame_id = "tag36h11:7"
            half_yaw = math.radians(25.0) * 0.5
            root_half = math.sqrt(0.5)
            transform.transform.rotation.x = (
                math.sin(half_yaw) * root_half
            )
            transform.transform.rotation.y = (
                -math.cos(half_yaw) * root_half
            )
            transform.transform.rotation.z = (
                math.sin(half_yaw) * root_half
            )
            transform.transform.rotation.w = (
                math.cos(half_yaw) * root_half
            )
            return transform
        raise AssertionError(
            f"Unexpected TF lookup: {frame_a} <- {frame_b}"
        )


def target_command(sensor_id):
    tag = PoseStamped()
    tag.header.frame_id = "body"
    tag.pose.orientation.w = 1.0

    offset = PoseStamped()
    offset.header.frame_id = "body"
    offset.pose.position.x = 1.0
    offset.pose.orientation.w = 1.0

    return ManipulatorToTagCommand(
        command_id=CommandID.MOVE_ARM_TO_TAG,
        stamp=Time(),
        tag_pose=tag,
        tag_id=7,
        offset=offset,
        orientation_mode=OrientationModes.CUSTOM_ORIENTATION.value,
        motion_sensor_id=sensor_id,
    )


def tag_alias_command(orientation_mode):
    tag = PoseStamped()
    tag.header.frame_id = "body"
    half_yaw = math.radians(25.0) * 0.5
    root_half = math.sqrt(0.5)
    tag.pose.orientation.x = math.sin(half_yaw) * root_half
    tag.pose.orientation.y = -math.cos(half_yaw) * root_half
    tag.pose.orientation.z = math.sin(half_yaw) * root_half
    tag.pose.orientation.w = math.cos(half_yaw) * root_half

    offset = PoseStamped()
    offset.header.frame_id = "Tag_7"
    offset.pose.position.x = 0.5
    offset.pose.orientation.w = 1.0

    return ManipulatorToTagCommand(
        command_id=CommandID.MOVE_ARM_TO_TAG,
        stamp=Time(),
        tag_pose=tag,
        tag_id=7,
        offset=offset,
        orientation_mode=orientation_mode,
        motion_sensor_id="hand",
    )


def resolver(transformer):
    geometry = MovementGeometryResolver(transformer)
    geometry.resolve_tag_alias = lambda frame_id: "tag36h11:7"
    geometry.can_transform = lambda to_frame, from_frame: True
    return geometry


@pytest.mark.parametrize("sensor_id", ["hall_probe", "hand"])
def test_tag_command_returns_requested_probe_pose_without_applying_mount_offset(sensor_id):
    transformer = FakeTransformer()
    goal = target_command(sensor_id).compute_goal_pose(transformer)

    assert goal.header.frame_id == "body"
    assert goal.pose.position.x == pytest.approx(1.0)
    assert goal.pose.position.y == pytest.approx(0.0)
    assert goal.pose.position.z == pytest.approx(0.0)
    assert goal.pose.orientation.x == pytest.approx(0.0)
    assert goal.pose.orientation.y == pytest.approx(0.0)
    assert goal.pose.orientation.z == pytest.approx(0.0)
    assert goal.pose.orientation.w == pytest.approx(1.0)
    assert not any(
        frame_a == "hand"
        for frame_a, _ in transformer.calls
    )


def test_relative_to_tag_keeps_local_offset_then_points_probe_x_along_tag_negative_z():
    transformer = FakeTransformer()
    command = tag_alias_command(OrientationModes.TAG_ORIENTATION.value)

    assert resolver(
        transformer
    ).resolve_and_transform_offset_if_tag(command)

    assert command.offset.header.frame_id == "body"
    assert command.offset.pose.orientation.x == pytest.approx(0.0)
    assert command.offset.pose.orientation.y == pytest.approx(0.0)
    assert command.offset.pose.orientation.z == pytest.approx(0.0)
    assert command.offset.pose.orientation.w == pytest.approx(1.0)

    goal = command.compute_goal_pose(transformer)
    half_yaw = math.radians(25.0) * 0.5
    assert goal.pose.orientation.x == pytest.approx(0.0, abs=1e-12)
    assert goal.pose.orientation.y == pytest.approx(0.0, abs=1e-12)
    assert goal.pose.orientation.z == pytest.approx(math.sin(half_yaw))
    assert goal.pose.orientation.w == pytest.approx(math.cos(half_yaw))


def test_custom_zero_orientation_still_uses_tag_heading():
    transformer = FakeTransformer()
    command = tag_alias_command(
        OrientationModes.CUSTOM_ORIENTATION.value
    )

    assert resolver(
        transformer
    ).resolve_and_transform_offset_if_tag(command)

    half_yaw = math.radians(25.0) * 0.5
    assert command.offset.pose.orientation.x == pytest.approx(0.0)
    assert command.offset.pose.orientation.y == pytest.approx(0.0)
    assert command.offset.pose.orientation.z == pytest.approx(
        math.sin(half_yaw)
    )
    assert command.offset.pose.orientation.w == pytest.approx(
        math.cos(half_yaw)
    )
