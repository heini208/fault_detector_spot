"""Tests for strict inspection and map models."""

import math
from dataclasses import replace

import pytest

from fault_detector_spot.inspection.model.models import (
    ImagePoint,
    InspectionObject,
    InspectionRoutine,
    ProbePoint,
    PreApproachPathPoint,
    ReferenceTag,
    ReferenceView,
)
from fault_detector_spot.shared.geometry.models import (
    PoseData,
    QuaternionData,
    Vector3Data,
)
from fault_detector_spot.mapping.model.models import (
    MapDefinition,
    ObjectApproach,
    Waypoint,
)


def make_probe(probe_point_id="point_a") -> ProbePoint:
    return ProbePoint(
        probe_point_id=probe_point_id,
        display_name=probe_point_id,
        aligned_preapproach_pose_object=PoseData.identity(),
        target_surface_distance_m=0.01,
        position_tolerance_m=0.005,
        orientation_tolerance_rad=0.05,
        measurement_duration_sec=1.0,
        aligned_preapproach_distance_m=0.08,
        reference_pixel=ImagePoint(u=100, v=200),
        reference_view_id="slot1_hand",
    )


def make_custom_probe(probe_point_id="custom") -> ProbePoint:
    return replace(
        make_probe(probe_point_id),
        fully_custom=True,
        final_probe_pose_object=PoseData.identity(),
        target_surface_distance_m=0.0,
        aligned_preapproach_distance_m=0.0,
        reference_pixel=None,
        reference_view_id=None,
    )


def make_routine(routine_id="magnetic_scan", tag_id=23) -> InspectionRoutine:
    return InspectionRoutine(
        routine_id=routine_id,
        display_name=routine_id,
        reference_tag=ReferenceTag(tag_id=tag_id, tag_family="36h11"),
        reference_views=[ReferenceView(
            controlled_frame_pose_object=PoseData.identity(),
            controlled_frame="hand_color_image_sensor",
            reference_dataset_path="reference/magnetic_scan",
            view_id="slot1_hand",
            camera_id="hand",
            slot_index=0,
        )],
        probe_points=[make_probe()],
    )


def make_object() -> InspectionObject:
    return InspectionObject(
        object_id="motor_a",
        display_name="Motor A",
        routines=[
            make_routine("magnetic_scan", 23),
            make_routine("temperature_scan", 24),
        ],
    )


def test_inspection_object_round_trip_preserves_routine_and_reference_view_order():
    original = make_object()
    routine = original.routines[0]
    routine.reference_views = [replace(
        routine.reference_views[0], view_id=f"slot{index + 1}_{camera}",
        camera_id=camera, slot_index=index,
        controlled_frame=f"{camera}_frame",
        reference_dataset_path=f"reference/{routine.routine_id}/{camera}",
    ) for index, camera in enumerate(("hand", "left", "right"))]

    restored = InspectionObject.from_dict(original.to_dict())

    assert restored == original
    assert [routine.routine_id for routine in restored.routines] == [
        "magnetic_scan", "temperature_scan",
    ]
    assert [routine.reference_tag.tag_id for routine in restored.routines] == [23, 24]
    assert [view.view_id for view in restored.routines[0].reference_views] == [
        "slot1_hand", "slot2_left", "slot3_right",
    ]
    serialized = restored.routines[0].to_dict()
    assert serialized["reference_views"] == [view.to_dict() for view in routine.reference_views]
    assert "reference_view" not in serialized
    assert "sensor_id" not in serialized
    assert "reference_tag" not in restored.to_dict()


def test_routine_base_position_round_trip_is_optional_and_planar():
    routine = make_routine()
    assert "base_position" not in routine.to_dict()
    assert "base_body_height_m" not in routine.to_dict()
    assert InspectionRoutine.from_dict(routine.to_dict()).base_body_height_m == 0.0

    base_position = PoseData.identity()
    base_position.position.x = -1.25
    base_position.position.y = 0.40
    base_position.orientation.z = math.sin(math.radians(-35.0) * 0.5)
    base_position.orientation.w = math.cos(math.radians(-35.0) * 0.5)
    routine.base_position = base_position
    routine.base_body_height_m = -0.12

    restored = InspectionRoutine.from_dict(routine.to_dict())
    restored.validate()

    assert restored.base_position == base_position
    assert restored.to_dict()["base_position"] == base_position.to_dict()
    assert restored.base_body_height_m == -0.12
    assert restored.to_dict()["base_body_height_m"] == -0.12

    restored.base_position.position.z = 0.01
    with pytest.raises(ValueError, match="planar tag-relative"):
        restored.validate()


@pytest.mark.parametrize("height", [-0.2, 0.0, 0.2])
def test_routine_base_body_height_accepts_stationary_height_bounds(height):
    routine = make_routine()
    routine.base_body_height_m = height
    restored = InspectionRoutine.from_dict(routine.to_dict())
    restored.validate()
    assert restored.base_body_height_m == height


@pytest.mark.parametrize("height", [-0.201, 0.201, float("inf"), float("nan")])
def test_routine_base_body_height_rejects_invalid_saved_height(height):
    serialized = make_routine().to_dict()
    serialized["base_body_height_m"] = height
    with pytest.raises(ValueError, match="Body height"):
        routine = InspectionRoutine.from_dict(serialized)
        routine.validate()


def test_uncaptured_routine_round_trip_preserves_empty_reference_views():
    routine = InspectionRoutine(
        routine_id="magnetic_scan",
        display_name="Magnetic scan",
        reference_tag=ReferenceTag(tag_id=23, tag_family="36h11"),
    )
    restored = InspectionRoutine.from_dict(routine.to_dict())
    restored.validate()
    assert restored == routine
    assert restored.to_dict()["reference_views"] == []


@pytest.mark.parametrize("include_custom", [False, True])
def test_surface_probe_points_require_a_captured_reference_view(include_custom):
    routine = InspectionRoutine(
        routine_id="magnetic_scan",
        display_name="Magnetic scan",
        reference_tag=ReferenceTag(tag_id=23, tag_family="36h11"),
        probe_points=[make_probe()],
    )
    if include_custom:
        routine.probe_points.insert(0, make_custom_probe())
    with pytest.raises(ValueError, match="requires a reference view"):
        routine.validate()


@pytest.mark.parametrize("with_reference_view", [False, True])
def test_custom_probe_still_rejects_unknown_reference_view(with_reference_view):
    routine = make_routine()
    if not with_reference_view:
        routine.reference_views = []
    routine.probe_points = [replace(
        make_custom_probe(), reference_view_id="missing",
    )]

    with pytest.raises(ValueError, match="unknown reference view"):
        routine.validate()


def test_probe_point_round_trip_preserves_execution_geometry():
    original = make_probe()
    original.aligned_preapproach_pose_object.position.x = 0.08
    restored = ProbePoint.from_dict(original.to_dict())
    restored.validate()
    assert restored == original
    assert "safe_approach_pose_object" not in restored.to_dict()
    assert restored.aligned_preapproach_pose_object.position.x == 0.08
    assert restored.target_surface_distance_m == 0.01
    assert restored.aligned_preapproach_distance_m == 0.08
    serialized = restored.to_dict()
    assert "probe_pose_object" not in serialized
    assert "aligned_preapproach_pose_object" in serialized


def test_legacy_probe_sensor_path_is_ignored_on_load():
    serialized = make_probe().to_dict()
    serialized["sensor_path"] = "magnetic/field"

    restored = ProbePoint.from_dict(serialized)

    assert not hasattr(restored, "sensor_path")
    assert "sensor_path" not in restored.to_dict()


@pytest.mark.parametrize(
    "distance",
    [0.0, -0.01, 0.059, float("inf"), float("nan")],
)
def test_probe_point_requires_safe_absolute_preapproach_distance(distance):
    probe_point = make_probe()
    probe_point.aligned_preapproach_distance_m = distance
    with pytest.raises(ValueError):
        probe_point.validate()


def test_probe_point_accepts_exact_minimum_distance_separation():
    probe_point = make_probe()
    probe_point.target_surface_distance_m = 0.10
    probe_point.aligned_preapproach_distance_m = 0.15
    probe_point.validate()


def test_probe_point_rejects_invalid_approved_pose():
    probe_point = make_probe()
    probe_point.aligned_preapproach_pose_object.orientation.w = 2.0
    with pytest.raises(ValueError, match="Quaternion must be normalized"):
        probe_point.validate()


@pytest.mark.parametrize(
    "field_name",
    ["aligned_preapproach_pose_object", "aligned_preapproach_distance_m"],
)
def test_incomplete_probe_point_format_is_rejected(field_name):
    serialized = make_probe().to_dict()
    serialized.pop(field_name)
    with pytest.raises(ValueError):
        ProbePoint.from_dict(serialized)


def test_old_nominal_probe_pose_format_is_rejected():
    serialized = make_probe().to_dict()
    serialized["probe_pose_object"] = PoseData.identity().to_dict()
    serialized.pop("aligned_preapproach_pose_object")

    with pytest.raises(ValueError, match="pose"):
        ProbePoint.from_dict(serialized)


def test_routine_reference_view_requires_persisted_dataset():
    routine = make_routine()
    routine.reference_views[0].reference_dataset_path = None
    with pytest.raises(ValueError, match="requires a dataset path"):
        routine.validate()


def test_duplicate_routine_id_is_rejected():
    inspection_object = make_object()
    inspection_object.routines[1].routine_id = "magnetic_scan"
    with pytest.raises(ValueError, match="Duplicate routine ID"):
        inspection_object.validate()


@pytest.mark.parametrize("custom", [False, True])
def test_duplicate_probe_point_id_is_rejected(custom):
    routine = make_routine()
    if custom:
        routine.reference_views = []
        routine.probe_points = [make_custom_probe(), make_custom_probe()]
    else:
        routine.probe_points.append(make_probe())
    with pytest.raises(ValueError, match="Duplicate probe point ID"):
        routine.validate()


def test_non_normalized_quaternion_is_rejected():
    routine = make_routine()
    routine.reference_views[0].controlled_frame_pose_object = PoseData.identity()
    routine.reference_views[0].controlled_frame_pose_object.orientation.w = 2.0
    with pytest.raises(ValueError, match="Quaternion must be normalized"):
        routine.validate()


def test_old_object_format_is_rejected():
    with pytest.raises(ValueError, match="routines"):
        InspectionObject.from_dict({"id": "motor_a", "tag_id": 23})


def test_map_validates_internal_and_external_references():
    definition = MapDefinition(
        map_id="laboratory",
        display_name="Laboratory",
        waypoints=[Waypoint(
            waypoint_id="motor_front",
            display_name="Motor front",
            pose_map=PoseData.identity(),
        )],
        object_approaches=[ObjectApproach(
            approach_id="motor_a_front",
            display_name="Motor A front",
            object_id="motor_a",
            waypoint_id="motor_front",
        )],
    )
    definition.validate()
    definition.validate_object_references({"motor_a"})
    with pytest.raises(ValueError, match="Unknown inspection object"):
        definition.validate_object_references(set())


def test_routine_without_any_reference_tag_is_rejected():
    serialized = make_object().to_dict()
    serialized["routines"][0].pop("reference_tag")
    with pytest.raises(ValueError, match="reference_tag"):
        InspectionObject.from_dict(serialized)


@pytest.mark.parametrize("value", [True, 1.0, 1.5, "1", None])
@pytest.mark.parametrize("model, data, field", [
    (ImagePoint, {"u": 1, "v": 2}, "u"),
    (ReferenceTag, {"tag_id": 1, "tag_family": "36h11"}, "tag_id"),
    (ReferenceView, make_routine().reference_views[0].to_dict(), "slot_index"),
])
def test_persisted_integer_fields_are_not_coerced(model, data, field, value):
    with pytest.raises(ValueError, match="integer"):
        model.from_dict({**data, field: value})


@pytest.mark.parametrize("value", [True, 12, None, "", " "])
@pytest.mark.parametrize("model, data, field", [
    (ReferenceTag, {"tag_id": 1, "tag_family": "36h11"}, "tag_family"),
    (ReferenceView, make_routine().reference_views[0].to_dict(), "controlled_frame"),
    (ProbePoint, make_probe().to_dict(), "probe_point_id"),
    (InspectionRoutine, make_routine().to_dict(), "display_name"),
    (InspectionObject, make_object().to_dict(), "object_id"),
])
def test_persisted_text_fields_are_not_coerced(model, data, field, value):
    with pytest.raises(ValueError, match="must be text|must not be empty"):
        model.from_dict({**data, field: value})


@pytest.mark.parametrize("value", [True, "0.1", None, float("nan"), float("inf")])
@pytest.mark.parametrize("field", [
    "target_surface_distance_m", "aligned_preapproach_distance_m",
    "position_tolerance_m", "orientation_tolerance_rad", "measurement_duration_sec",
    "pre_approach_speed_scale", "final_probe_speed_scale", "final_position_tolerance_m",
])
def test_persisted_probe_numbers_are_not_coerced(field, value):
    with pytest.raises(ValueError, match="finite"):
        ProbePoint.from_dict({**make_probe().to_dict(), field: value})


@pytest.mark.parametrize("model, data, field", [
    (ImagePoint, {"u": 1, "v": 2}, "u"),
    (ReferenceTag, {"tag_id": 1, "tag_family": "36h11"}, "tag_family"),
    (InspectionRoutine, make_routine().to_dict(), "routine_id"),
    (ProbePoint, make_probe().to_dict(), "measurement_duration_sec"),
])
def test_missing_required_scalars_report_the_expected_type(model, data, field):
    incomplete = {key: value for key, value in data.items() if key != field}
    with pytest.raises(ValueError, match="must be"):
        model.from_dict(incomplete)


@pytest.mark.parametrize("value", [True, "0.1", None, float("nan"), float("inf")])
@pytest.mark.parametrize("model", [Vector3Data, QuaternionData])
def test_persisted_geometry_rejects_invalid_numbers(model, value):
    with pytest.raises(ValueError, match="finite"):
        model.from_dict({"x": value, "y": 0, "z": 0, "w": 1})


@pytest.mark.parametrize("model", [ImagePoint(True, 0), ReferenceTag(True, "36h11")])
def test_programmatic_integer_fields_do_not_accept_booleans(model):
    with pytest.raises(ValueError, match="integer"):
        model.validate()


def test_legacy_optional_probe_and_path_defaults_are_preserved():
    data = make_probe().to_dict()
    for field in (
        "pre_approach_speed_scale", "final_probe_speed_scale",
        "final_position_tolerance_m", "pre_approach_path", "final_probe_path",
    ):
        data.pop(field)
    restored = ProbePoint.from_dict(data)
    assert restored == make_probe()
    path = PreApproachPathPoint.from_dict({"name": "approach", "pose_object": PoseData.identity().to_dict()})
    assert path == PreApproachPathPoint("approach", PoseData.identity())
