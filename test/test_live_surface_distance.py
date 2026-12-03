"""Tests for live sensor-frame surface distance and correction."""

import math
import struct

import pytest
from sensor_msgs.msg import CameraInfo, Image

from fault_detector_spot.inspection.geometry.surface_plane import SurfacePlane
from fault_detector_spot.inspection.sensing.live_surface_distance import (
    SurfaceDistanceSample,
    aggregate_surface_distance_samples,
    bounded_surface_distance_correction,
    measure_probe_surface_distance,
)
from fault_detector_spot.shared.geometry.models import (
    PoseData,
    QuaternionData,
    Vector3Data,
)
from fault_detector_spot.inspection.setup.reference_view_depth_projection import (
    ImageRegion,
)


def planar_depth(width=21, height=21, depth_m=0.20):
    image = Image()
    image.header.frame_id = "hand_depth"
    image.header.stamp.sec = 10
    image.width = width
    image.height = height
    image.encoding = "32FC1"
    image.step = width * 4
    image.data = b"".join(
        struct.pack("<f", depth_m)
        for _ in range(width * height)
    )
    info = CameraInfo()
    info.header.frame_id = "hand_depth"
    info.width = width
    info.height = height
    info.k = [
        100.0,
        0.0,
        float(width // 2),
        0.0,
        100.0,
        float(height // 2),
        0.0,
        0.0,
        1.0,
    ]
    return image, info


def probe_to_camera_pose(offset_m=0.10):
    half_angle = math.radians(90.0) * 0.5
    return PoseData(
        position=Vector3Data(x=-offset_m, y=0.0, z=0.0),
        orientation=QuaternionData(
            x=0.0,
            y=math.sin(half_angle),
            z=0.0,
            w=math.cos(half_angle),
        ),
    )


def opposite_probe_to_camera_pose():
    half_angle = math.radians(-90.0) * 0.5
    return PoseData(
        position=Vector3Data(x=0.10, y=0.0, z=0.0),
        orientation=QuaternionData(
            x=0.0,
            y=math.sin(half_angle),
            z=0.0,
            w=math.cos(half_angle),
        ),
    )


def distance_sample(
    distance_m,
    stamp_seconds,
    frame_id="hand_depth",
    surface_plane_probe=None,
):
    return SurfaceDistanceSample(
        distance_m=distance_m,
        stamp_seconds=stamp_seconds,
        frame_id=frame_id,
        sample_count=30,
        valid_pixel_ratio=0.8,
        spread_m=0.001,
        source_region=ImageRegion(x=0, y=0, width=3, height=3),
        surface_plane_probe=surface_plane_probe,
    )


def fitted_plane(distance_m):
    return SurfacePlane(
        point=Vector3Data(x=distance_m, y=0.0, z=0.0),
        normal=Vector3Data(x=-1.0, y=0.0, z=0.0),
        frame_id="probe",
        inlier_count=30,
        sample_count=30,
        inlier_ratio=1.0,
        rmse_m=0.001,
    )


def test_measurement_reports_positive_x_sensor_to_surface_distance():
    image, info = planar_depth()

    sample = measure_probe_surface_distance(
        image,
        info,
        probe_to_camera_pose(),
    )

    assert sample.distance_m == pytest.approx(0.10, abs=1e-5)
    assert sample.frame_id == "hand_depth"
    assert sample.stamp_seconds == pytest.approx(10.0)
    assert sample.sample_count >= 12


def test_measurement_uses_attached_sensor_origin_not_camera_origin():
    image, info = planar_depth(depth_m=0.25)

    short_sensor = measure_probe_surface_distance(
        image,
        info,
        probe_to_camera_pose(offset_m=0.05),
    )
    long_sensor = measure_probe_surface_distance(
        image,
        info,
        probe_to_camera_pose(offset_m=0.15),
    )

    assert short_sensor.distance_m == pytest.approx(0.20, abs=1e-5)
    assert long_sensor.distance_m == pytest.approx(0.10, abs=1e-5)
    assert short_sensor.distance_m - long_sensor.distance_m == pytest.approx(
        0.10,
        abs=1e-5,
    )


def test_measurement_rejects_surface_behind_probe_axis():
    image, info = planar_depth()

    with pytest.raises(ValueError, match="local \\+X"):
        measure_probe_surface_distance(
            image,
            info,
            opposite_probe_to_camera_pose(),
        )


def test_tilted_surface_has_measured_normal_and_perpendicular_distance():
    from test_surface_normal import plane_depth_values
    image, info = planar_depth()
    angle = math.radians(20.0)
    values = plane_depth_values(21, 21, info,
                               (math.sin(angle), 0.0, -math.cos(angle)), 0.20)
    image.data = b"".join(struct.pack("<f", value) for value in values)
    sample = measure_probe_surface_distance(image, info, probe_to_camera_pose())
    normal = sample.surface_plane_probe.normal
    assert normal.x == pytest.approx(-math.cos(angle), abs=1e-5)
    assert abs(normal.z) == pytest.approx(math.sin(angle), abs=1e-5)
    assert sample.distance_m == pytest.approx(0.10 * math.cos(angle), abs=1e-5)


@pytest.mark.parametrize(
    "measured,target,expected",
    [
        (0.05, 0.03, 0.01),
        (0.01, 0.03, -0.01),
        (0.0305, 0.03, 0.0),
    ],
)
def test_correction_is_directional_and_bounded(
    measured,
    target,
    expected,
):
    result = bounded_surface_distance_correction(
        measured,
        target,
        maximum_step_m=0.01,
    )

    assert result.inward_correction_m == pytest.approx(expected)


def test_measurement_rejects_depth_without_probe_axis_support():
    image, info = planar_depth(depth_m=1.0)

    with pytest.raises(ValueError, match="local \\+X"):
        measure_probe_surface_distance(
            image,
            info,
            probe_to_camera_pose(),
        )


def test_three_stable_frames_verify_only_when_every_frame_is_in_tolerance():
    samples = [
        distance_sample(0.029, 10.0),
        distance_sample(0.031, 10.1),
        distance_sample(0.030, 10.2),
    ]

    result = aggregate_surface_distance_samples(
        samples,
        target_distance_m=0.03,
        maximum_step_m=0.02,
    )

    assert result.verified
    assert result.sample_count == 3
    assert result.sample_span_sec == pytest.approx(0.2)
    assert result.peak_to_peak_m == pytest.approx(0.002)
    assert result.correction.inward_correction_m == 0.0


@pytest.mark.parametrize(
    "older_distance", [None, 0.20], ids=["fresh-window", "discard-older-frame"],
)
def test_recent_frames_produce_one_bounded_correction_without_requiring_planes(older_distance):
    samples = [
        distance_sample(0.079, 10.0),
        distance_sample(0.080, 10.1),
        distance_sample(0.081, 10.2),
    ]
    if older_distance is not None:
        samples.insert(0, distance_sample(older_distance, 9.0))

    result = aggregate_surface_distance_samples(
        samples, target_distance_m=0.03, maximum_step_m=0.02,
    )

    assert not result.verified
    assert result.sample_count == 3
    assert result.distance_m == pytest.approx(0.08)
    assert result.correction.inward_correction_m == pytest.approx(0.02)
    assert result.surface_plane_probe is None


@pytest.mark.parametrize("stamps, message", [
    ((10.0, 10.0, 10.2), "at least 3 distinct"),
    ((10.0, 10.05, 10.10), "sampling window"),
])
def test_aggregate_requires_distinct_samples_spanning_the_window(stamps, message):
    with pytest.raises(ValueError, match=message):
        aggregate_surface_distance_samples(
            [distance_sample(0.08, stamp) for stamp in stamps],
            target_distance_m=0.03, maximum_step_m=0.02,
        )


@pytest.mark.parametrize("distances, stability_limit, message", [
    ((0.028, 0.032, 0.038), 0.006, "unstable"),
    ((0.024, 0.030, 0.036), 0.020, "direction"),
])
def test_aggregate_rejects_unstable_or_directionally_mixed_frames(distances, stability_limit, message):
    samples = [
        distance_sample(distance, stamp)
        for distance, stamp in zip(distances, (10.0, 10.1, 10.2))
    ]
    with pytest.raises(ValueError, match=message):
        aggregate_surface_distance_samples(
            samples,
            target_distance_m=0.03,
            maximum_step_m=0.02,
            stability_tolerance_m=stability_limit,
        )


def test_instability_diagnostic_describes_only_the_selected_recent_window():
    samples = [
        distance_sample(0.20, 9.0),
        distance_sample(0.079, 10.0),
        distance_sample(0.080, 10.1),
        distance_sample(0.091, 10.2),
    ]

    with pytest.raises(ValueError) as error:
        aggregate_surface_distance_samples(
            samples,
            target_distance_m=0.03,
            maximum_step_m=0.02,
            stability_tolerance_m=0.006,
        )

    assert str(error.value) == (
        "Surface-distance frames are unstable: "
        "peak-to-peak 12.00 mm > 6.00 mm limit; "
        "distance range 79.00–91.00 mm across "
        "3 selected frames spanning 0.200 s"
    )


@pytest.mark.parametrize("distances, stability_limit", [
    ((0.079, 0.080, 0.081), 0.006),
    ((0.079, 0.081, 0.083, 0.077), 0.010),
], ids=["exact-median-plane", "newest-equidistant-plane"])
def test_aggregate_chooses_nearest_median_plane_with_newest_tie_break(distances, stability_limit):
    planes = [fitted_plane(distance) for distance in distances]
    samples = [
        distance_sample(distance, 10.0 + index * 0.1, surface_plane_probe=plane)
        for index, (distance, plane) in enumerate(zip(distances, planes))
    ]

    result = aggregate_surface_distance_samples(
        samples, target_distance_m=0.03, maximum_step_m=0.02,
        minimum_samples=len(samples), stability_tolerance_m=stability_limit,
    )

    assert result.distance_m == pytest.approx(0.080)
    assert result.surface_plane_probe is planes[1]
