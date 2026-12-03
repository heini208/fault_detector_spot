"""Tests for mapless base-camera object resolution."""

import math

import pytest

from geometry_msgs.msg import PoseStamped
from rclpy.time import Time

from fault_detector_spot.inspection.execution.live_object_pose_resolver import (
    LiveObjectPoseResolver,
)
from fault_detector_spot.inspection.model.models import (
    InspectionObject,
    InspectionRoutine,
    ReferenceTag,
)
from fault_detector_spot.inspection.model.resolved_object_pose import (
    ObjectPoseState,
)


ROUTINE_ID = "scan"


def make_object() -> InspectionObject:
    """Create a valid map-independent object."""
    return InspectionObject(
        object_id="panel",
        display_name="Panel",
        routines=[
            InspectionRoutine(
                routine_id=ROUTINE_ID,
                display_name="Scan",
                reference_tag=ReferenceTag(
                    tag_id=7,
                    tag_family="36h11",
                ),
            )
        ],
    )


def make_marker(
    x: float = 1.0,
    frame_id: str = "odom",
    stamp_sec: int = 10,
    stamp_nanosec: int = 100_000_000,
    orientation_w: float = 1.0,
) -> PoseStamped:
    """Create a timestamped marker pose."""
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp.sec = stamp_sec
    pose.header.stamp.nanosec = stamp_nanosec
    pose.pose.position.x = x
    pose.pose.orientation.w = orientation_w
    return pose


def test_reference_tag_pose_is_the_object_pose():
    """The selected routine tag directly defines the object frame."""
    result = LiveObjectPoseResolver().resolve(
        make_object(),
        ROUTINE_ID,
        make_marker(),
        Time(seconds=10.2),
        observed_tag_id=7,
        observation_source="base",
    )

    assert result.state == ObjectPoseState.LIVE
    assert result.is_probe_usable
    assert result.frame_id == "odom"
    assert math.isclose(
        result.selected_pose.pose.position.x,
        1.0,
    )


def test_default_freshness_accepts_one_hz_spot_observation():
    """A one-second-old base observation remains usable by default."""
    result = LiveObjectPoseResolver().resolve(
        make_object(),
        ROUTINE_ID,
        make_marker(stamp_sec=9, stamp_nanosec=100_000_000),
        Time(seconds=10.2),
        observed_tag_id=7,
        observation_source="base",
    )

    assert LiveObjectPoseResolver().maximum_age_sec == 3.0
    assert result.state == ObjectPoseState.LIVE
    assert math.isclose(result.observation_age_sec, 1.1)


def test_missing_marker_is_unavailable():
    """No base observation produces no probe reference."""
    result = LiveObjectPoseResolver().resolve(
        make_object(),
        ROUTINE_ID,
        None,
        Time(seconds=10.2),
    )

    assert result.state == ObjectPoseState.UNAVAILABLE
    assert not result.is_probe_usable


def test_stale_marker_is_unavailable():
    """A cached but old marker is rejected for probing."""
    result = LiveObjectPoseResolver(
        maximum_age_sec=0.25
    ).resolve(
        make_object(),
        ROUTINE_ID,
        make_marker(stamp_sec=9, stamp_nanosec=0),
        Time(seconds=10.0),
        observed_tag_id=7,
    )

    assert result.state == ObjectPoseState.UNAVAILABLE
    assert "stale" in result.message


@pytest.mark.parametrize("options, message", [
    ({"observed_tag_id": 8}, "routine tag"),
    ({"observed_tag_id": 7, "observation_source": "hand"}, "base-camera"),
], ids=["wrong-tag", "hand-camera"])
def test_only_selected_routine_base_camera_tag_can_define_object_frame(options, message):
    result = LiveObjectPoseResolver().resolve(
        make_object(), ROUTINE_ID, make_marker(), Time(seconds=10.2), **options,
    )

    assert result.state == ObjectPoseState.INVALID
    assert not result.is_probe_usable
    assert message in result.message


@pytest.mark.parametrize("marker_options, message", [
    ({"frame_id": "body"}, "expected 'odom'"),
    ({"orientation_w": 0.0}, "norm is zero"),
    ({"x": math.nan}, "non-finite"),
    ({"orientation_w": 2.0}, "normalized"),
], ids=["wrong-frame", "zero-quaternion", "nonfinite-position", "nonunit-quaternion"])
def test_invalid_marker_geometry_cannot_be_used_for_probe_motion(marker_options, message):
    result = LiveObjectPoseResolver().resolve(
        make_object(), ROUTINE_ID, make_marker(**marker_options),
        Time(seconds=10.2), observed_tag_id=7,
    )

    assert result.state == ObjectPoseState.INVALID
    assert not result.is_probe_usable
    assert message in result.message


def test_unknown_routine_is_invalid():
    result = LiveObjectPoseResolver().resolve(
        make_object(),
        "missing",
        make_marker(),
        Time(seconds=10.2),
        observed_tag_id=7,
    )

    assert result.state == ObjectPoseState.INVALID
    assert result.tag_id is None
