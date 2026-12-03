"""Tests for the presentation-only sensor mount UI."""

import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt5.QtCore import QCoreApplication, QEvent
from PyQt5.QtWidgets import QApplication

from fault_detector_spot.ui.sensor.controls import SensorControls
from fault_detector_spot.ui.sensor.models import SensorTopicSuggestion


@pytest.fixture(scope="module", autouse=True)
def application():
    return QApplication.instance() or QApplication([])


def definition(
    sensor_id="test",
    display_name="Test sensor",
    position=(0.20, -0.01, 0.03),
    rotation_degrees=(0.0, 0.0, 90.0),
    channels=(),
):
    return SimpleNamespace(
        sensor_id=sensor_id,
        display_name=display_name,
        probe_frame=f"{sensor_id}_probe",
        position=position,
        orientation=(0.0, 0.0, 0.0, 1.0),
        rotation_degrees=rotation_degrees,
        channels=channels,
    )


def channel(
    channel_id="magnetic_field",
    topic="/sensors/bmm150_probe/magnetic_field",
    message_type="sensor_msgs/msg/MagneticField",
    source_kind="ros_topic",
):
    return SimpleNamespace(
        channel_id=channel_id,
        topic=topic,
        message_type=message_type,
        source_kind=source_kind,
    )


def attachment(
    status,
    active_sensor_id="",
    pending_sensor_id="",
    attachment_revision=0,
):
    return SimpleNamespace(
        status=SimpleNamespace(value=status),
        active_sensor_id=active_sensor_id,
        pending_sensor_id=pending_sensor_id,
        attachment_revision=attachment_revision,
        selected_sensor_id=pending_sensor_id or active_sensor_id,
    )


@pytest.fixture
def controls(application):
    widget = SensorControls()
    yield widget
    widget.close()
    widget.deleteLater()
    QCoreApplication.sendPostedEvents(None, QEvent.DeferredDelete)


def test_create_mount_can_remove_default_channel_without_selecting_attachment(controls):
    created, selections = [], []
    controls.create_requested.connect(created.append)
    controls.select_requested.connect(selections.append)
    assert not controls.mount_id_field.isReadOnly()
    assert not controls.display_name_field.isReadOnly()
    assert controls.probe_frame_field.isReadOnly()
    assert all(float(field.text()) == 0 for field in
               (*controls.translation_fields, *controls.rotation_fields))
    controls.mount_id_field.setText("test")
    controls.display_name_field.setText("Test sensor")
    assert controls.probe_frame_field.text() == "test_probe"
    assert controls.channel_content.isHidden()
    controls.channel_toggle_button.click()
    assert not controls.channel_content.isHidden()
    assert controls.channel_table.item(0, 0).text() == "spot_geometry"
    controls.channel_table.selectRow(0)
    controls.remove_channel_button.click()

    controls.save_mount_button.click()

    intent, = created
    assert (intent.sensor_id, intent.display_name, intent.channels) == ("test", "Test sensor", ())
    assert selections == []


def test_channel_editor_values_are_saved_only_after_adding_the_row(controls):
    controls.mount_id_field.setText("bmm150_probe")
    controls.display_name_field.setText("BMM150 probe")
    controls.apply_topic_suggestions((
        SensorTopicSuggestion("/sensors/bmm150_probe/magnetic_field", ("sensor_msgs/msg/MagneticField",)),
        SensorTopicSuggestion("/active_map", ("nav_msgs/msg/OccupancyGrid",)),
    ))
    controls.channel_id_field.setText("magnetic_field")
    assert controls.channel_topic_field.findText("/sensors/bmm150_probe/magnetic_field") >= 0
    controls.channel_topic_field.setCurrentText("/sensors/bmm150_probe/magnetic_field")
    assert controls.channel_message_type_field.currentText() == "sensor_msgs/msg/MagneticField"
    created = []
    controls.create_requested.connect(created.append)

    controls.save_mount_button.click()
    assert [(row.channel_id, row.source_kind) for row in created[0].channels] == [
        ("spot_geometry", "spot_geometry"),
    ]
    controls.save_channel_button.click()
    controls.save_mount_button.click()

    assert len(created) == 2
    geometry, measurement = created[1].channels
    assert geometry == created[0].channels[0]
    assert (measurement.channel_id, measurement.topic, measurement.message_type) == (
        "magnetic_field", "/sensors/bmm150_probe/magnetic_field", "sensor_msgs/msg/MagneticField",
    )


def test_live_suggestions_preserve_manually_entered_offline_channel(controls):
    controls.channel_topic_field.setEditText("/offline/custom/value")
    controls.channel_message_type_field.setEditText("custom_msgs/msg/Value")

    controls.apply_topic_suggestions((
        SensorTopicSuggestion("/online/value", ("std_msgs/msg/Float64",)),
    ))

    assert controls.channel_topic_field.currentText() == "/offline/custom/value"
    assert controls.channel_message_type_field.currentText() == "custom_msgs/msg/Value"


def test_edit_preserves_saved_precision_then_updates_transform_and_channel(controls):
    stored = definition(position=(0.12345678901234568, 0.2, 0.3), channels=(channel(),))
    stored.orientation = (0.0, 0.7071067811865475, 0.0, 0.7071067811865476)
    stored.rotation_degrees = (0.0, 90.0, 0.0)
    controls.apply_definitions((stored,))
    controls.apply_attachment_state(attachment("active"))
    controls.mount_table.selectRow(0)
    created, updated = [], []
    controls.create_requested.connect(created.append)
    controls.update_requested.connect(updated.append)

    controls.edit_mount_button.click()

    assert controls.mount_table.item(0, 3).text() == "Manual"
    assert controls.mount_id_field.text() == stored.sensor_id
    assert controls.mount_id_field.isReadOnly()
    assert controls.display_name_field.text() == stored.display_name
    assert tuple(float(field.text()) for field in controls.translation_fields) == pytest.approx(stored.position)
    assert tuple(float(field.text()) for field in controls.rotation_fields) == stored.rotation_degrees
    assert float(controls.translation_fields[0].text()) != stored.position[0]
    assert controls.channel_table.rowCount() == 1
    assert controls.channel_table.item(0, 0).text() == "magnetic_field"
    controls.save_mount_button.click()
    assert updated[0].translation_m == stored.position
    assert updated[0].orientation == stored.orientation

    controls.translation_fields[0].setText("0.25")
    controls.channel_table.selectRow(0)
    controls.channel_id_field.setText("field")
    controls.save_channel_button.click()
    controls.save_mount_button.click()

    assert created == []
    assert len(updated) == 2
    assert updated[1].sensor_id == stored.sensor_id
    assert updated[1].translation_m == (0.25, *stored.position[1:])
    assert updated[1].orientation == stored.orientation
    assert [row.channel_id for row in updated[1].channels] == ["field"]

    controls.discard_mount_button.click()

    assert controls.mount_id_field.text() == controls.display_name_field.text() == ""
    assert not controls.mount_id_field.isReadOnly()
    assert all(float(field.text()) == 0 for field in
               (*controls.translation_fields, *controls.rotation_fields))
    assert controls.channel_table.item(0, 0).text() == "spot_geometry"


def test_detected_head_id_is_optional_and_manual_creation_remains_available(controls):
    controls.apply_sensor_head_connection(SimpleNamespace(
        status="no_heads", expected_sensor_id="", connected_sensor_ids=(), detail="No heads",
    ))
    assert not controls.use_detected_mount_button.isEnabled()
    assert controls.mount_id_field.isEnabled()
    assert controls.save_mount_button.isEnabled()

    controls.apply_sensor_head_connection(SimpleNamespace(
        status="unassigned", expected_sensor_id="", connected_sensor_ids=("bmm150_probe",), detail="Unassigned",
    ))
    assert controls.mount_id_field.text() == ""
    assert controls.detected_mount_dropdown.currentData() == "bmm150_probe"
    controls.use_detected_mount_button.click()
    assert controls.mount_id_field.text() == "bmm150_probe"
    controls.mount_id_field.setText("manual_offline_probe")
    assert controls.mount_id_field.text() == "manual_offline_probe"


@pytest.mark.parametrize("sensor_id, feedback", [("test", "already exists"), ("hand_tip", "read-only")])
def test_create_cannot_overwrite_an_existing_or_default_mount(controls, sensor_id, feedback):
    controls.apply_definitions((definition(),))
    controls.mount_id_field.setText(sensor_id)
    controls.display_name_field.setText("Replacement")
    created = []
    controls.create_requested.connect(created.append)

    controls.save_mount_button.click()

    assert created == []
    assert feedback in controls.transform_status_value.text()
    if sensor_id == "test":
        assert "Edit Sensor" in controls.transform_status_value.text()


@pytest.mark.parametrize("sensor_id, selected_id, allowed, feedback", [
    ("test", "test", False, "Remove or switch"),
    ("hand_tip", "", False, "read-only"),
    ("hand_tip", "other", False, "read-only"),
    ("hand_tip", "hand_tip", False, "read-only"),
    ("custom", "", True, ""),
])
def test_edit_and_delete_protection_uses_mount_identity(controls, sensor_id, selected_id, allowed, feedback):
    controls.apply_definitions((definition(sensor_id, "hand_closed"),))
    controls.apply_attachment_state(attachment("active", active_sensor_id=selected_id))
    controls.mount_table.selectRow(0)
    deleted = []
    controls.delete_requested.connect(deleted.append)

    assert controls.edit_mount_button.isEnabled() is allowed
    assert controls.delete_mount_button.isEnabled() is allowed
    assert feedback in controls.edit_mount_button.toolTip()
    # The guards also reject direct invocation when the button is disabled.
    controls.edit_selected_sensor()
    controls._request_sensor_deletion()

    assert controls.mount_id_field.text() == (sensor_id if allowed else "")
    assert deleted == ([sensor_id] if allowed else [])
    assert controls.select_mount_button.isEnabled()
    if allowed:
        assert controls.save_mount_button.isEnabled()
    if sensor_id == "hand_tip":
        assert controls.mount_table.item(0, 3).text() == "Default (stock hand)"


def test_no_sensor_state_uses_real_hand_frame(controls):
    controls.apply_definitions(())
    controls.apply_attachment_state(attachment("none", attachment_revision=4))

    assert controls.mount_table.rowCount() == 0
    assert controls.attachment_name_value.text() == "No sensor"
    assert controls.attachment_status_value.text() == "Confirmation pending"
    assert controls.attachment_probe_frame_value.text() == "hand"


def test_sensor_workspace_has_no_ros_or_backend_ownership():
    path = (
        Path(__file__).parents[1]
        / "fault_detector_spot"
        / "ui"
        / "sensor"
        / "controls.py"
    )
    source = path.read_text(encoding="utf-8")

    forbidden = (
        "rclpy",
        "fault_detector_msgs",
        "SensorRepository",
        "SensorAttachmentController",
        "CommandController",
        "create_subscription",
        "create_client",
        "call_async",
    )

    for value in forbidden:
        assert value not in source


def test_main_ui_routes_save_edit_and_confirmed_delete_without_selecting_attachment(application, monkeypatch):
    from PyQt5.QtCore import QTimer
    import fault_detector_spot.ui.fault_detector_ui as ui_module

    # Keep real sensor widgets and wiring; unrelated ROS inputs stay offline.
    monkeypatch.setattr(ui_module, "PostureStateSource", lambda _node: SimpleNamespace(
        posture=lambda: None, destroy=lambda: None,
    ))
    monkeypatch.setattr(ui_module.RecordingControls, "init_ros_communication", lambda _self: None)
    ui = ui_module.Fault_Detector_UI()
    for timer in ui.findChildren(QTimer):
        timer.stop()
    registry = Mock()
    ui.sensor_registry_client = registry
    ui.sensor_attachment_client = Mock()
    answers = iter((ui_module.QMessageBox.No, ui_module.QMessageBox.Yes))
    confirm = Mock(side_effect=lambda *_args: next(answers))
    monkeypatch.setattr(ui_module.QMessageBox, "question", confirm)
    try:
        controls = ui.sensor_controls
        controls.mount_id_field.setText("probe")
        controls.display_name_field.setText("Probe")
        intent = controls._definition_intent()
        controls.save_mount_button.click()
        expected = ("probe", "Probe", intent.translation_m, intent.rotation_degrees, intent.channels)
        extras = dict(head_geometry=intent.head_geometry, collision_mesh=intent.collision_mesh,
                      orientation=intent.orientation)
        registry.create_sensor.assert_called_once_with(*expected, **extras)
        assert not controls.save_mount_button.isEnabled()
        ui._process_sensor_save_result(True, "Saved")
        assert controls.mount_id_field.text() == ""
        assert controls.transform_status_value.text() == "Saved"

        saved = definition("probe", "Probe", intent.translation_m, intent.rotation_degrees, intent.channels)
        saved.orientation = None
        ui._sensor_definitions = {"probe": saved}
        controls.apply_definitions((saved,))
        controls.apply_attachment_state(attachment("active"))
        controls.mount_table.selectRow(0)
        controls.edit_mount_button.click()
        controls.save_mount_button.click()
        registry.update_sensor.assert_called_once_with(*expected, **extras)
        ui._process_sensor_save_result(True, "Updated")

        controls.delete_mount_button.click()
        registry.delete_sensor.assert_not_called()
        controls.delete_mount_button.click()
        registry.delete_sensor.assert_called_once_with("probe")
        assert confirm.call_args.args[2] == 'Delete sensor mount "Probe"?'
        assert confirm.call_args.args[4] == ui_module.QMessageBox.No
        assert not ui.sensor_attachment_client.mock_calls
    finally:
        ui.sensor_registry_client = None
        ui.sensor_attachment_client = None
        ui.close()
        ui.deleteLater()
        QCoreApplication.sendPostedEvents(None, QEvent.DeferredDelete)
