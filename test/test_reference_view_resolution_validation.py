"""Tests for reference capture with different registered resolutions."""

from fault_detector_msgs.msg import TagElement
from sensor_msgs.msg import Image
from sensing_test_support import depth_image, pinhole_camera_info

from fault_detector_spot.shared.geometry.models import (
    PoseData,
)
from fault_detector_spot.inspection.setup.reference_view_validation import (
    validate_reference_view_inputs,
)


def make_inputs():
    """Create synchronized RGB and lower-resolution registered depth."""
    rgb = Image()
    rgb.header.frame_id = "hand_color_image_sensor"
    rgb.header.stamp.sec = 10
    rgb.width = 8
    rgb.height = 6
    rgb.encoding = "rgb8"
    rgb.step = 24
    rgb.data = bytes(rgb.step * rgb.height)

    depth = depth_image(
        [1000] * 12, 4, 3, encoding="16UC1", frame_id="hand_color_image_sensor",
    )
    depth.header.stamp.sec = 10
    depth.header.stamp.nanosec = 10_000_000
    depth_camera_info = pinhole_camera_info(
        4, 3, fx=100.0, fy=100.0, cx=1.5, cy=1.0,
        frame_id="hand_color_image_sensor",
    )
    rgb_camera_info = pinhole_camera_info(
        8, 6, fx=200.0, fy=200.0, cx=3.5, cy=2.5,
        frame_id="hand_color_image_sensor",
    )

    tag = TagElement()
    tag.id = 23
    tag.pose.header.frame_id = "body"
    tag.pose.header.stamp.sec = 10
    tag.pose.pose.orientation.w = 1.0
    return rgb, depth, rgb_camera_info, depth_camera_info, tag


def test_registered_depth_may_use_a_different_resolution():
    """Only depth and its CameraInfo must share dimensions."""
    rgb, depth, rgb_camera_info, depth_camera_info, tag = make_inputs()

    validate_reference_view_inputs(
        rgb,
        depth,
        depth_camera_info,
        tag,
        expected_reference_tag_id=23,
        controlled_frame_pose_object=PoseData.identity(),
        controlled_frame="hand_color_image_sensor",
        rgb_camera_info=rgb_camera_info,
    )
