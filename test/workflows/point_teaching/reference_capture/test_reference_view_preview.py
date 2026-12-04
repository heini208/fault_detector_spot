"""Tests for remote reference previews in inspection controls."""

import os
from types import SimpleNamespace

import pytest
from fault_detector_msgs.msg import ProbeSetupIntent, ProbeSetupState
from PyQt5.QtWidgets import QLabel
from sensor_msgs.msg import Image

from fault_detector_spot.ui.inspection.finalizing_controls import (
    FinalizingInspectionControls,
)
from qt_test_support import application


os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


class FakeProbeSetupClient:
    def __init__(self):
        self.context_id = "probe-context"
        self.preview_requests = []

    def request_preview(self, view_id):
        self.preview_requests.append(view_id)
        return SimpleNamespace()


class FakeUI:
    def __init__(self):
        self.node = None
        self.status_label = QLabel()
        self.probe_setup_client = FakeProbeSetupClient()
        self.requests = []

    def execute_probe_setup(self, intent):
        self.requests.append(intent)
        return "request"

    def show_setup_unavailable(self, workflow):
        return False


def image():
    message = Image()
    message.width = 4
    message.height = 3
    message.encoding = "rgb8"
    message.step = 12
    message.data = bytes([0] * 36)
    return message


def setup_state():
    state = ProbeSetupState()
    state.context_id = "probe-context"
    state.state = ProbeSetupState.STATE_READY
    state.object_ids = ["motor"]
    state.selected_object_id = "motor"
    state.routine_ids = ["scan"]
    state.selected_routine_id = "scan"
    state.reference_view_ids = ["slot1_hand"]
    state.reference_camera_ids = ["hand"]
    state.selected_reference_view_id = "slot1_hand"
    state.has_reference_pixel = True
    state.reference_pixel_u = 2
    state.reference_pixel_v = 1
    return state


def preview(view_id="slot1_hand"):
    return SimpleNamespace(
        reference_view_id=view_id,
        camera_id="hand",
        slot_index=0,
        image=image(),
        selectable_x=0,
        selectable_y=0,
        selectable_width=4,
        selectable_height=3,
    )


def test_state_requests_preview_from_application_service(application):
    ui = FakeUI()
    controls = FinalizingInspectionControls(ui)
    ui.probe_setup_client.preview_requests.clear()
    ui.requests.clear()

    controls.apply_setup_state(setup_state())

    assert ui.probe_setup_client.preview_requests == ["slot1_hand"]
    assert ui.requests == []


@pytest.mark.parametrize("offset", [(0, 0), (103, 57)])
def test_preview_preserves_authoritative_source_pixel_until_camera_changes(application, offset):
    controls = FinalizingInspectionControls(FakeUI())
    state = setup_state()
    state.reference_pixel_u += offset[0]
    state.reference_pixel_v += offset[1]
    controls.apply_setup_state(state)
    response = preview()
    response.selectable_x, response.selectable_y = offset

    assert controls.apply_reference_preview(response) is True

    widget = controls.reference_view_widget
    assert widget.selected_image_point.u == 2 + offset[0]
    assert widget.selected_image_point.v == 1 + offset[1]
    assert controls._reference_view_id == "slot1_hand"

    controls.ui.requests.clear()
    dropdown = controls.reference_camera_dropdown
    dropdown.setCurrentIndex(dropdown.findData(""))

    assert widget.selected_image_point is None
    assert controls._reference_view_id == ""
    assert not controls.clear_reference_pixel_button.isEnabled()
    assert [intent.operation for intent in controls.ui.requests] == [
        ProbeSetupIntent.OPERATION_CLEAR_REFERENCE_PIXEL,
    ]


def test_stale_preview_is_ignored(application):
    controls = FinalizingInspectionControls(FakeUI())
    controls.apply_setup_state(setup_state())

    assert controls.apply_reference_preview(preview("old_view")) is False
    assert controls._reference_view_id == ""
