"""Reference previews follow the current selection and survive delayed services."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from PyQt5.QtCore import QCoreApplication, QEvent
from PyQt5.QtWidgets import QApplication, QLabel
from fault_detector_msgs.msg import ProbeSetupIntent, ProbeSetupMotionIntent, ProbeSetupState
from fault_detector_msgs.srv import CloseSetup, GetProbeReferencePreview
from rclpy.task import Future
from sensor_msgs.msg import Image

from fault_detector_spot.ui.inspection.finalizing_controls import FinalizingInspectionControls
import fault_detector_spot.ui.ros.probe_setup_client as module


class Service:
    def __init__(self, *_args):
        self.ready = True
        self.requests = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request, **_kwargs):
        future = Future()
        self.requests.append((request, future))
        return future

    server_is_ready = service_is_ready
    send_goal_async = call_async

    def destroy(self):
        pass


@pytest.fixture
def client(monkeypatch):
    app = QApplication.instance() or QApplication([])
    previous_widgets = set(app.topLevelWidgets())
    node = Mock(create_client=Mock(side_effect=Service))
    monkeypatch.setattr(module, "ActionClient", Service)
    client = module.ProbeSetupClient(node, "ui")
    yield client
    client.destroy()
    for widget in set(app.topLevelWidgets()) - previous_widgets:
        widget.hide()
        widget.deleteLater()
    QCoreApplication.sendPostedEvents(None, QEvent.DeferredDelete)


def state(**changes):
    values = dict(client_id="ui", context_id="context", request_id="selection", revision=1,
                  state=ProbeSetupState.STATE_READY, object_ids=["motor"], selected_object_id="motor",
                  routine_ids=["scan"], selected_routine_id="scan",
                  reference_view_ids=["slot6_hand", "slot1_frontleft", "slot2_frontright",
                                      "slot3_left", "slot4_right", "slot5_back"],
                  reference_camera_ids=["hand", "frontleft", "frontright", "left", "right", "back"])
    return ProbeSetupState(**(values | changes))


def preview(camera="hand", view="slot6_hand"):
    return GetProbeReferencePreview.Response(
        success=True, reference_view_id=view, camera_id=camera,
        image=Image(width=4, height=3, encoding="rgb8", step=12, data=bytes(36)),
        selectable_width=4, selectable_height=3,
    )


@pytest.fixture
def controls(client):
    ui = SimpleNamespace(node=None, status_label=QLabel(), probe_setup_client=client,
                         execute_probe_reference_capture=client.capture_reference_views,
                         execute_probe_setup=client.execute, show_setup_unavailable=lambda *_: False)
    controls = FinalizingInspectionControls(ui)
    client.state_changed.connect(controls.apply_setup_state)
    client.preview_received.connect(controls.apply_reference_preview)
    client._receive_state(state())
    return controls


def finish_capture(client, snapshot):
    result = Future()
    client._capture_client.requests[-1][1].set_result(SimpleNamespace(
        accepted=True, get_result_async=lambda: result))
    result.set_result(SimpleNamespace(result=SimpleNamespace(state=snapshot)))


def test_unavailable_preview_retries_latest_request_once_when_service_recovers(client):
    client._receive_state(state())
    service = client._preview_client
    service.ready = False
    assert client.request_preview(" slot6_hand ") is None
    assert client.request_preview("slot6_hand") is None
    retry = client.node.create_timer.call_args.args[1]
    retry()
    assert service.requests == []

    service.ready = True
    retry()
    retry()
    (request, future), = service.requests
    assert (request.client_id, request.context_id, request.reference_view_id) == (
        "ui", "context", "slot6_hand")
    received = []
    client.preview_received.connect(received.append)
    response = preview()
    future.set_result(response)
    assert received == [response]


@pytest.mark.parametrize("transition", ["new_request", "close_and_reopen"])
def test_old_preview_cannot_replace_the_current_request(client, transition):
    client._receive_state(state())
    old = client.request_preview("slot6_hand")
    if transition == "close_and_reopen":
        client.close().set_result(CloseSetup.Response(closed=True))
        client.open()
        client._execute_client.requests[-1][1].set_result(SimpleNamespace(
            state=state(context_id="new-context")))
    current = client.request_preview("slot6_hand")
    received = []
    client.preview_received.connect(received.append)
    expected = preview()
    current.set_result(expected)
    old.set_result(preview())
    assert received == [expected]


@pytest.mark.parametrize("camera,view", [("left", "slot3_left"), ("right", "slot4_right"),
                                         ("back", "slot5_back")])
def test_preloads_front_and_hand_then_caches_other_cameras_on_demand(controls, client, camera, view):
    service = client._preview_client
    assert [request.reference_view_id for request, _ in service.requests] == [
        "slot6_hand", "slot1_frontleft", "slot2_frontright"]
    service.requests[0][1].set_result(preview())
    dropdown = controls.reference_camera_dropdowns[0]
    dropdown.setCurrentIndex(dropdown.findData(camera))
    request, future = service.requests[-1]
    assert request.reference_view_id == view
    future.set_result(preview(camera, view))
    assert controls.reference_view_widget.has_image
    count = len(service.requests)
    dropdown.setCurrentIndex(dropdown.findData("hand"))
    dropdown.setCurrentIndex(dropdown.findData(camera))
    assert len(service.requests) == count
    assert controls.reference_view_widget.has_image


@pytest.mark.parametrize("change", ["object", "routine", "reference_replacement"])
def test_old_back_camera_reply_cannot_repopulate_a_changed_selection(controls, client, change):
    dropdown = controls.reference_camera_dropdowns[0]
    dropdown.setCurrentIndex(dropdown.findData("back"))
    old = client._preview_client.requests[-1][1]
    if change == "reference_replacement":
        controls.replace_reference_view_checkbox.setChecked(True)
        assert controls.handle_capture_reference_view()
        assert client._capture_client.requests[-1][0].replace_existing
        finish_capture(client, state(revision=2, request_id="capture", state=ProbeSetupState.STATE_SUCCEEDED))
    else:
        client._receive_state(state(revision=2, **{f"selected_{change}_id": "replacement"}))
    old.set_result(preview("back", "slot5_back"))

    dropdown.setCurrentIndex(dropdown.findData("hand"))
    count = len(client._preview_client.requests)
    dropdown.setCurrentIndex(dropdown.findData("back"))
    assert len(client._preview_client.requests) == count + 1
    assert not controls.reference_view_widget.has_image
    client._preview_client.requests[-1][1].set_result(preview("back", "slot5_back"))
    assert controls.reference_view_widget.has_image


@pytest.mark.parametrize("saved_views", [False, True])
@pytest.mark.parametrize("outcome", [ProbeSetupState.STATE_FAILED, ProbeSetupState.STATE_CANCELLED],
                         ids=["failed", "cancelled"])
def test_failed_capture_reports_saved_views_and_allows_retry(controls, client, saved_views, outcome):
    references = {} if saved_views else dict(reference_view_ids=[], reference_camera_ids=[])
    client._receive_state(state(revision=2, **references))
    count = len(client._preview_client.requests)
    dialog = controls.refinement_dialog
    assert controls.handle_capture_reference_view()
    assert not dialog.capture_reference_button.isEnabled()
    assert not dialog.retake_reference_button.isEnabled()
    finish_capture(client, state(revision=3, request_id="capture", state=outcome,
                                 detail="Capture unavailable", **references))
    assert len(client._preview_client.requests) == count
    assert dialog.reference_status_label.text().startswith("Capture unavailable")
    assert ("Saved reference views remain visible." in dialog.reference_status_label.text()) == saved_views
    assert dialog.capture_reference_button.isEnabled() and dialog.retake_reference_button.isEnabled()
    assert dialog.use_existing_reference_button.isEnabled()
    assert not dialog.approve_reference_button.isEnabled()
    assert controls.handle_capture_reference_view()
    assert len(client._capture_client.requests) == 2


@pytest.mark.parametrize("active", ["motion", "finalization", "capture"])
def test_metadata_remains_available_during_actions_but_transactions_serialize(client, active):
    client._receive_state(state())
    if active == "motion":
        assert client.execute_motion(ProbeSetupMotionIntent())
    elif active == "finalization":
        assert client.finalize_refinement(False)
    else:
        assert client.capture_reference_views()
    # Capture has an independent local action lock; the server decides lane eligibility.
    if active != "capture":
        assert client.capture_reference_views()
    assert client.capture_reference_views() is None
    assert len(client._capture_client.requests) == 1

    intent = ProbeSetupIntent(operation=ProbeSetupIntent.OPERATION_REFRESH)
    assert client.execute(intent)
    assert client.execute(intent) is None
    assert client.capture_reference_views() is None
    assert len(client._execute_client.requests) == 1
    client._execute_client.requests[-1][1].set_result(SimpleNamespace(state=state(revision=2)))
    assert client.execute(intent)
