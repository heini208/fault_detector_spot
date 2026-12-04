"""Tests for the registered-depth geometry adapter."""

import numpy as np
import pytest
from sensing_test_support import depth_image, pinhole_camera_info

from fault_detector_spot.inspection.geometry.depth_point_cloud import (
    create_organized_depth_point_cloud,
)


def make_camera_info(width=3, height=2):
    return pinhole_camera_info(
        width, height, fx=100.0, fy=200.0, cx=1.0, cy=0.5, projection=True,
    )


def make_16uc1(values, width=3, height=2, bigendian=False, step=None):
    return depth_image(
        values, width, height, encoding="16UC1", bigendian=bigendian,
        step=step,
    )


def test_depth_cloud_preserves_depth_pixel_layout():
    cloud = create_organized_depth_point_cloud(
        make_16uc1([0, 0, 0, 0, 0, 2000]),
        make_camera_info(),
    )

    assert cloud.points_camera.shape == (2, 3, 3)
    assert cloud.valid_mask.tolist() == [
        [False, False, False],
        [False, False, True],
    ]
    assert cloud.depth_m[1, 2] == pytest.approx(2.0)
    assert cloud.point_camera(2, 1) == pytest.approx(
        np.array([0.02, 0.005, 2.0])
    )


def test_depth_cloud_uses_processed_projection_intrinsics():
    camera_info = make_camera_info(width=3, height=1)
    camera_info.k = [
        50.0,
        0.0,
        0.0,
        0.0,
        50.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ]
    camera_info.p = [
        200.0,
        0.0,
        1.0,
        0.0,
        0.0,
        200.0,
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
        0.0,
    ]

    cloud = create_organized_depth_point_cloud(
        make_16uc1([0, 0, 2000], width=3, height=1),
        camera_info,
    )

    assert cloud.point_camera(2, 0) == pytest.approx(
        np.array([0.01, 0.0, 2.0])
    )


def test_depth_cloud_falls_back_to_raw_intrinsics_when_projection_is_empty():
    camera_info = make_camera_info(width=3, height=1)
    camera_info.p = [0.0] * 12
    camera_info.k = [
        100.0,
        0.0,
        1.0,
        0.0,
        100.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ]

    cloud = create_organized_depth_point_cloud(
        make_16uc1([0, 0, 2000], width=3, height=1),
        camera_info,
    )

    assert cloud.point_camera(2, 0) == pytest.approx(
        np.array([0.02, 0.0, 2.0])
    )


def test_depth_cloud_rejects_stereo_projection_translation():
    camera_info = make_camera_info()
    camera_info.p[3] = -20.0

    with pytest.raises(ValueError, match="projection translation"):
        create_organized_depth_point_cloud(
            make_16uc1([1000] * 6),
            camera_info,
        )


def test_depth_cloud_rejects_non_finite_projection_matrix():
    camera_info = make_camera_info()
    camera_info.p[11] = float("nan")

    with pytest.raises(ValueError, match="projection matrix is not finite"):
        create_organized_depth_point_cloud(
            make_16uc1([1000] * 6),
            camera_info,
        )
