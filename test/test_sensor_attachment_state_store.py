"""Tests for persisted physical sensor selection."""

import pytest

from fault_detector_spot.inspection.repository.sensor_attachment_state_store import (
    PersistedSensorAttachmentSelection,
    SensorAttachmentStateStore,
)


@pytest.mark.parametrize("sensor_id,revision", [("bmm150_01", 7), ("", 3)],
                         ids=["mounted-sensor", "bare-hand"])
def test_selection_round_trip_and_clear(tmp_path, sensor_id, revision):
    store = SensorAttachmentStateStore(tmp_path / "attachment.yaml")
    assert store.load() is None
    selection = PersistedSensorAttachmentSelection(sensor_id, revision)

    store.save(selection)
    assert store.load() == selection
    store.clear()
    assert store.load() is None


@pytest.mark.parametrize("sensor_id,revision", [("bmm150_01", -1), ("../sensor", 1)],
                         ids=["negative-revision", "invalid-id"])
def test_invalid_selection_is_rejected_without_writing(tmp_path, sensor_id, revision):
    store = SensorAttachmentStateStore(tmp_path / "attachment.yaml")
    with pytest.raises(ValueError):
        store.save(PersistedSensorAttachmentSelection(sensor_id, revision))
    assert store.load() is None
