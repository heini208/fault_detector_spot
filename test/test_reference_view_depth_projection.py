"""Tests for registered-depth projection of selected reference pixels."""


import pytest
from sensing_test_support import depth_image, pinhole_camera_info

from fault_detector_spot.inspection.model.models import ImagePoint
from fault_detector_spot.inspection.setup.reference_view_depth_projection import (
    project_reference_pixel,
)


def make_camera_info(width=3, height=2):
    return pinhole_camera_info(
        width, height, fx=100.0, fy=200.0, cx=1.0, cy=0.5, frame_id="hand_color_image_sensor",
    )


def make_16uc1(values, width=3, height=2, bigendian=False, step=None):
    return depth_image(
        values, width, height, encoding="16UC1", bigendian=bigendian,
        step=step, frame_id="hand_color_image_sensor",
    )


def test_projects_exact_16uc1_pixel_into_camera_frame():
    """Millimetre depth is back-projected with the camera matrix."""
    result = project_reference_pixel(
        ImagePoint(u=2, v=1),
        make_16uc1([0, 0, 0, 0, 0, 2000]),
        make_camera_info(),
        search_radius_px=0,
    )

    assert result.depth_m == pytest.approx(2.0)
    assert result.point_camera.x == pytest.approx(0.02)
    assert result.point_camera.y == pytest.approx(0.005)
    assert result.point_camera.z == pytest.approx(2.0)
    assert result.sampled_pixel == ImagePoint(u=2, v=1)
    assert result.frame_id == "hand_color_image_sensor"


def test_missing_local_depth_is_rejected():
    """A point cannot be accepted without a nearby valid measurement."""
    with pytest.raises(ValueError, match="No valid depth"):
        project_reference_pixel(
            ImagePoint(u=1, v=1),
            make_16uc1([0, 0, 0, 0, 0, 0]),
            make_camera_info(),
            search_radius_px=1,
        )


def test_mismatched_camera_dimensions_are_rejected():
    """Projection cannot mix calibration from another image size."""
    with pytest.raises(ValueError, match="width does not match"):
        project_reference_pixel(
            ImagePoint(u=1, v=1),
            make_16uc1([1000] * 6),
            make_camera_info(width=4, height=2),
        )
