"""Tests for extracted probe definition authoring."""

from dataclasses import replace

import pytest

from fault_detector_spot.inspection.repository.object_repository import ObjectRepository

from fault_detector_spot.inspection.model.models import (
    ReferenceView,
)
from fault_detector_spot.shared.geometry.models import (
    PoseData,
)
from fault_detector_spot.inspection.setup.probe_definition_service import (
    ProbeDefinitionService,
)


@pytest.fixture
def service(tmp_path):
    objects = ObjectRepository(tmp_path)
    return ProbeDefinitionService(objects), objects


def test_definition_service_builds_snapshot_metadata(service):
    definitions, objects = service
    definitions.create_object(
        "motor",
        "Motor",
    )
    definitions.create_routine(
        "motor",
        "magnetic_scan",
        "Magnetic scan",
        7,
        "36h11",
    )
    definition = objects.load("motor")
    routine = definition.get_routine("magnetic_scan")
    stored = replace(
        routine,
        reference_views=[
            ReferenceView(
                controlled_frame_pose_object=PoseData.identity(),
                controlled_frame="hand_depth",
                reference_dataset_path=(
                    "reference_datasets/magnetic_scan/set/slot1_hand"
                ),
                view_id="slot1_hand",
                camera_id="hand",
                slot_index=0,
            )
        ],
    )
    objects.save(replace(definition, routines=[stored]))

    metadata = definitions.selected_definition_lists(
        "motor",
        "magnetic_scan",
        ("motor",),
    )

    assert metadata[0] == ("magnetic_scan",)
    assert metadata[1] == ("slot1_hand",)
    assert metadata[2] == ("hand",)
    assert metadata[4] == 7
    assert metadata[5] == "36h11"
    assert metadata[6] is False
    assert metadata[7] is False
    assert len(metadata) == 8

    base_position = PoseData.identity()
    base_position.position.x = -1.0
    definitions.set_routine_base_position(
        "motor",
        "magnetic_scan",
        base_position,
        base_body_height_m=0.13,
    )
    metadata = definitions.selected_definition_lists(
        "motor",
        "magnetic_scan",
        ("motor",),
    )
    assert metadata[6] is True
    assert (
        objects.load("motor")
        .get_routine("magnetic_scan")
        .base_position
        == base_position
    )
    assert objects.load("motor").get_routine("magnetic_scan").base_body_height_m == 0.13


def test_definition_service_delete_operations_are_repository_owned(service):
    definitions, objects = service
    definitions.create_object(
        "motor",
        "Motor",
    )
    definitions.create_routine(
        "motor",
        "magnetic_scan",
        "Magnetic scan",
        7,
        "36h11",
    )

    assert definitions.delete_routine(
        "motor",
        "magnetic_scan",
    ) == ("motor", "magnetic_scan")
    assert objects.load("motor").routines == []
    assert definitions.delete_object("motor") == "motor"
    assert not objects.exists("motor")
