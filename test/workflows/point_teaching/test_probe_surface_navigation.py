"""A successful wizard surface move unlocks summary and finalization."""

from types import SimpleNamespace
from concurrent.futures import Future
from unittest.mock import Mock

import pytest
from fault_detector_msgs.msg import ApplicationCommandState, OperationalIntent, ProbeSetupIntent

from fault_detector_spot.inspection.setup.probe_refinement_session import RefinementStage
from fault_detector_spot.ui.inspection.finalizing_controls import FinalizingInspectionControls
from fault_detector_spot.ui.fault_detector_ui import Fault_Detector_UI
import fault_detector_spot.ui.ros.probe_setup_client as client_module
import fault_detector_spot.ui.ros.application_client as application_client_module
from workflows.point_teaching.test_probe_point_guided_workflow import FakeUI, application
from workflows.point_teaching.test_probe_safe_approach_navigation import safe_state


@pytest.fixture
def wizard(application):
    ui = FakeUI()
    ui.application_client = SimpleNamespace(client_id="probe-ui")
    operations, finalizations = [], []
    ui.execute_operation = lambda intent, context_id="": (
        operations.append((intent, context_id)) or "local-operation"
    )
    ui.execute_probe_refinement_finalization = lambda **kwargs: (
        finalizations.append(kwargs) or "finalization"
    )
    controls = FinalizingInspectionControls(ui)
    state = safe_state()
    state.context_id = "probe-context"
    state.safe_approach_motion_state = state.MOTION_REACHED
    state.alignment_motion_state = state.MOTION_REACHED
    state.surface_alignment_approved = True
    controls.apply_setup_state(state)
    controls.refinement_dialog.show_stage(RefinementStage.PROBE)
    controls.probe_point_id_field.setText("surface-point")
    controls.probe_point_display_name_field.setText("Surface point")
    controls.probe_position_tolerance_field.setText("0.01")
    controls.probe_orientation_tolerance_field.setText("0.05")
    controls.probe_measurement_duration_field.setText("1.0")
    controls._refresh_refinement_dialog()
    yield controls, state, operations, finalizations
    controls.refinement_dialog.hide()


def status(controls, state=ApplicationCommandState.STATE_SUCCEEDED, **changes):
    result = ApplicationCommandState()
    result.intent = OperationalIntent.INTENT_MOVE_CLOSE_TO_SURFACE
    result.context_id = controls._surface_move_context_id
    result.client_id = "probe-ui"
    result.request_id = "server-operation"
    result.state = state
    for key, value in changes.items():
        setattr(result, key, value)
    return result


@pytest.mark.parametrize("alignment_reached", [True, False])
def test_success_enables_footer_next_and_save_on_summary(wizard, alignment_reached):
    controls, state, operations, finalizations = wizard
    dialog = controls.refinement_dialog
    assert not dialog.next_button.isHidden()
    assert controls.refinement_buttons["probe"] == {}
    assert not dialog.next_button.isEnabled()
    assert controls.handle_test_surface_distance()
    intent, context_id = operations[-1]
    assert context_id.startswith(state.context_id + "/move-close-to-surface/")
    assert intent.intent == OperationalIntent.INTENT_MOVE_CLOSE_TO_SURFACE
    assert intent.target_surface_distance_m == pytest.approx(0.1)

    controls.handle_application_state(status(controls))
    # Subsequent authoritative snapshots must not hide/reset successful navigation.
    # Candidate reach is informational; the successful surface move admits summary.
    if not alignment_reached:
        state.alignment_motion_state = state.MOTION_NOT_TESTED
    controls.apply_setup_state(state)
    assert dialog.next_button.isEnabled()
    assert dialog.continue_to_summary_button.isEnabled()
    assert controls.handle_refinement_next()
    assert dialog.is_summary_page()
    assert "Step 5 of 5" in dialog.progress_label.text()
    assert dialog.next_button.isHidden()
    assert "Calculated from the approved alignment" in dialog.summary_final_pose_label.text()
    assert controls.approve_and_retract_button.isEnabled()
    controls.approve_and_retract_button.click()
    assert finalizations == [{
        "save_requested": True,
        "probe_point_id": "surface-point",
        "probe_point_display_name": "Surface point",
        "position_tolerance_m": 0.01,
        "orientation_tolerance_rad": 0.05,
        "measurement_duration_sec": 1.0,
    }]


@pytest.mark.parametrize("result", [
    ApplicationCommandState.STATE_RUNNING,
    ApplicationCommandState.STATE_FAILED,
    ApplicationCommandState.STATE_CANCELLED,
])
def test_unfinished_or_failed_surface_move_cannot_advance(wizard, result):
    controls, *_ = wizard
    assert controls.handle_test_surface_distance()
    controls.handle_application_state(status(controls, result))
    assert not controls.refinement_dialog.next_button.isEnabled()
    assert not controls.handle_refinement_next()
    assert not controls.approve_and_retract_button.isEnabled()


@pytest.mark.parametrize("rejected", [True, False], ids=["rejected", "uncertain"])
def test_only_confirmed_finalization_rejection_unlocks_saving(wizard, monkeypatch, rejected):
    controls, state, *_ = wizard
    goal_response = Future()
    transport = Mock()
    transport.send_goal_async.return_value = goal_response
    monkeypatch.setattr(client_module, "ActionClient", Mock(return_value=transport))
    client = client_module.ProbeSetupClient(Mock(), "probe-ui")
    client.context_id = state.context_id
    controls.ui.execute_probe_refinement_finalization = client.finalize_refinement
    harness = SimpleNamespace(inspection_controls=controls)
    client.finalization_rejected.connect(
        lambda detail: Fault_Detector_UI._process_probe_finalization_rejected(harness, detail)
    )
    client.request_rejected.connect(
        lambda detail: Fault_Detector_UI._process_probe_setup_rejected(harness, detail)
    )
    controls.handle_test_surface_distance()
    controls.handle_application_state(status(controls))
    assert controls.handle_refinement_next()
    assert controls.handle_approve_and_retract()
    client.request_rejected.emit("Unrelated setup request rejected")
    assert controls._probe_finalization_point_id == "surface-point"

    if rejected:
        goal_response.set_result(SimpleNamespace(accepted=False))
        assert controls._probe_finalization_point_id == ""
        assert controls._probe_finalization_scope is None
        assert "rejected" in controls.refinement_recovery_status_label.text()
    else:
        goal_response.set_exception(RuntimeError("Response lost"))
        assert controls._probe_finalization_point_id == "surface-point"
    assert controls.approve_and_retract_button.isEnabled() is rejected
    assert controls.refinement_dialog.close_button.isEnabled() is rejected
    assert controls.request_close_refinement_workflow() is rejected


@pytest.mark.parametrize("fully_custom", [False, True])
def test_finalization_keeps_abort_available_after_refresh(wizard, fully_custom):
    controls, state, *_ = wizard
    controls.handle_test_surface_distance()
    controls.handle_application_state(status(controls))
    state.fully_custom = fully_custom
    state.has_final_probe_candidate = True
    state.probe_pose_approved = True
    state.probe_motion_state = state.MOTION_REACHED
    controls.apply_setup_state(state)
    assert controls.handle_refinement_next()
    assert controls.handle_approve_and_retract()

    # Repeated rendering and authoritative updates must agree with the handlers.
    for update in (controls._refresh_refinement_dialog, lambda: controls.apply_setup_state(state)):
        update()
        assert not controls.refinement_dialog.close_button.isEnabled()
        assert controls.refinement_dialog.abort_button.isEnabled()
        assert controls.abort_probe_refinement_button.isEnabled()
    assert not controls.request_close_refinement_workflow()
    controls.ask_question = Mock(return_value=True)
    controls.handle_refinement_emergency_stop = Mock()
    submitted = len(controls.ui.requests)
    assert controls.handle_abort_probe_refinement()
    assert len(controls.ui.requests) == submitted + 1
    assert controls.ui.requests[-1].operation == ProbeSetupIntent.OPERATION_END_REFINEMENT
    assert controls.refinement_dialog.abort_button.isEnabled()
    assert controls.abort_probe_refinement_button.isEnabled()

    state.refinement_active = False
    controls.apply_setup_state(state)
    controls.refinement_dialog.open_mode_selection()
    assert controls.refinement_dialog.abort_button.isEnabled()
    assert controls.request_close_refinement_workflow()


@pytest.mark.parametrize("changes", [
    {"context_id": ""}, {"context_id": "another-setup"},
    {"client_id": "another-ui"},
])
def test_other_operation_success_does_not_complete_this_wizard(wizard, changes):
    controls, *_ = wizard
    controls.handle_test_surface_distance()
    controls.handle_application_state(status(controls, **changes))
    assert controls._surface_test_active
    assert not controls.refinement_dialog.next_button.isEnabled()
    assert not controls.handle_refinement_next()


@pytest.mark.parametrize("change", ["target", "context", "recovery"])
def test_changed_setup_or_recovery_invalidates_summary_admission(wizard, change):
    controls, state, *_ = wizard
    controls.handle_test_surface_distance()
    controls.handle_application_state(status(controls))
    if change == "target":
        state.target_surface_distance_m = 0.12
    elif change == "context":
        state.context_id = "another-setup"
    else:
        state.refinement_recovery_required = True
    controls.apply_setup_state(state)
    assert not controls.refinement_dialog.next_button.isEnabled()
    assert not controls.handle_refinement_next()
    assert not controls.approve_and_retract_button.isEnabled()


def test_surface_attempts_block_overlap_and_ignore_old_results(wizard):
    controls, state, operations, _ = wizard
    assert controls.handle_test_surface_distance()
    first_result = status(controls)
    assert not controls.handle_test_surface_distance()
    assert len(operations) == 1
    assert not controls.test_surface_distance_button.isEnabled()
    assert not controls.reference_target_distance_field.isEnabled()
    assert not controls.handle_refinement_back()
    controls.ask_question = Mock(return_value=True)
    controls.handle_refinement_emergency_stop = Mock()
    assert controls.handle_abort_probe_refinement()
    controls.handle_refinement_emergency_stop.assert_called_once()
    assert controls.refinement_dialog.abort_button.isEnabled()
    assert controls.abort_probe_refinement_button.isEnabled()
    assert not controls.request_close_refinement_workflow()
    controls.handle_application_state(first_result)
    assert controls.refinement_dialog.next_button.isEnabled()

    state.target_surface_distance_m = 0.12
    controls.apply_setup_state(state)
    assert controls.handle_test_surface_distance()
    assert operations[0][1] != operations[1][1]
    controls.handle_application_state(first_result)
    Fault_Detector_UI._process_operation_rejected(
        SimpleNamespace(inspection_controls=controls), operations[0][1], "Old rejection",
    )
    assert controls._surface_test_active
    assert not controls._surface_result_current()
    assert not controls.refinement_dialog.next_button.isEnabled()
    assert not controls.approve_and_retract_button.isEnabled()
    assert len(operations) == 2
    controls.handle_application_state(status(controls))
    assert controls._surface_result_current()
    assert controls.refinement_dialog.next_button.isEnabled()


def test_rejected_new_surface_attempt_keeps_next_disabled(wizard):
    controls, *_ = wizard
    controls.handle_test_surface_distance()
    controls.handle_application_state(status(controls))
    assert controls.refinement_dialog.next_button.isEnabled()
    controls.ui.execute_operation = lambda *args, **kwargs: None
    assert not controls.handle_test_surface_distance()
    assert not controls.refinement_dialog.next_button.isEnabled()
    assert not controls.handle_refinement_next()


@pytest.mark.parametrize("outcome", ["rejected", "synchronous_rejection", "uncertain"])
def test_surface_submission_releases_only_on_confirmed_rejection(wizard, monkeypatch, outcome):
    controls, *_ = wizard
    response = Future()
    transport = Mock()
    transport.send_goal_async.return_value = response
    monkeypatch.setattr(application_client_module, "ActionClient", Mock(return_value=transport))
    client = application_client_module.ApplicationClient(Mock(), "probe-ui")
    controls.ui.application_client = client
    controls.ui.execute_operation = client.execute
    harness = SimpleNamespace(inspection_controls=controls, status_label=Mock())
    client.operation_rejected.connect(
        lambda context, detail: Fault_Detector_UI._process_operation_rejected(harness, context, detail)
    )
    client.operation_uncertain.connect(
        lambda context, detail: Fault_Detector_UI._process_operation_uncertain(harness, context, detail)
    )
    client.state_changed.connect(controls.handle_application_state)
    try:
        if outcome == "synchronous_rejection":
            response.set_result(SimpleNamespace(accepted=False))
        submitted = controls.handle_test_surface_distance()
        if outcome == "uncertain":
            response.set_exception(RuntimeError("Response lost"))
            assert submitted
            assert controls._surface_test_active
            assert "unknown" in controls.surface_distance_test_status_label.text()
            assert not controls.handle_test_surface_distance()
            assert transport.send_goal_async.call_count == 1
            assert not controls.test_surface_distance_button.isEnabled()
            client._receive_state(status(
                controls, ApplicationCommandState.STATE_STOP_CONFIRMED,
                execution_instance_id="owner", status_sequence=1,
            ))
            assert not controls._surface_test_active
        else:
            if outcome == "rejected":
                assert submitted
                response.set_result(SimpleNamespace(accepted=False))
            else:
                assert not submitted
            assert not controls._surface_test_active
            assert controls._surface_move_context_id == ""
            assert controls._surface_move_target_m is None
            assert "rejected" in controls.surface_distance_test_status_label.text()
            assert controls.test_surface_distance_button.isEnabled()
        assert not controls.refinement_dialog.next_button.isEnabled()
        assert not controls.approve_and_retract_button.isEnabled()
    finally:
        client.destroy()


def test_leaving_probe_stage_invalidates_surface_success(wizard):
    controls, *_ = wizard
    assert controls.handle_test_surface_distance()
    controls.handle_application_state(status(controls))

    assert controls.handle_refinement_back()

    controls.refinement_dialog.show_stage(RefinementStage.PROBE)
    assert not controls.refinement_dialog.next_button.isEnabled()
    assert not controls.handle_refinement_next()
    assert not controls.approve_and_retract_button.isEnabled()


@pytest.mark.parametrize("context_change", [
    "replaced", "closed", "replaced_custom", "closed_custom",
])
def test_setup_change_clears_measurement_without_refresh(wizard, monkeypatch, context_change):
    controls, state, *_ = wizard
    assert controls.handle_test_surface_distance()
    controls.handle_application_state(status(controls))
    assert controls.handle_refinement_back()
    assert controls.handle_test_sensor_tip_distance()
    feedback = status(controls,
        ApplicationCommandState.STATE_RUNNING,
        intent=OperationalIntent.INTENT_MEASURE_SENSOR_TIP_DISTANCE,
        context_id=controls._sensor_tip_distance_context_id,
    )
    controls.handle_application_state(feedback)
    assert controls._sensor_tip_distance_request_id

    # Snapshot handling must discard stale correlation before rendering runs.
    monkeypatch.setattr(controls, "_refresh_refinement_dialog", lambda: None)
    state.fully_custom = context_change.endswith("_custom")
    if context_change.startswith("replaced"):
        state.context_id = "another-setup"
    else:
        state.refinement_active = False
    controls.apply_setup_state(state)

    assert not controls._sensor_tip_distance_test_active
    assert controls._sensor_tip_distance_context_id == ""
    assert controls._sensor_tip_distance_request_id == ""
    assert not controls._surface_test_active
    assert not controls._surface_move_succeeded
    assert controls._surface_move_target_m is None
    assert controls._surface_move_context_id == ""

    feedback.state = ApplicationCommandState.STATE_FAILED
    controls.handle_application_state(feedback)
    assert not controls._distance_failure_requires_retraction


def test_replaced_setup_ignores_late_surface_cancellation(wizard):
    controls, state, *_ = wizard
    assert controls.handle_test_surface_distance()
    late_feedback = status(controls, ApplicationCommandState.STATE_CANCELLED)
    state.context_id = "another-setup"
    controls.apply_setup_state(state)

    controls.handle_application_state(late_feedback)

    assert not controls._distance_failure_requires_retraction
    assert not controls._surface_test_active
    assert controls._surface_move_context_id == ""


def test_pause_and_resume_preserve_successful_surface_move(wizard):
    controls, *_ = wizard
    assert controls.handle_test_surface_distance()
    controls.handle_application_state(status(controls))
    presentation = controls._refinement_presentation
    dialog = controls.refinement_dialog
    assert dialog.next_button.isEnabled()

    assert dialog.close()
    assert not dialog.isVisible()
    assert controls.resume_refinement_dialog()

    assert controls._refinement_presentation is presentation
    assert controls._surface_move_succeeded
    assert dialog.isVisible()
    assert dialog.next_button.isEnabled()
    assert controls.handle_refinement_next()
    assert dialog.is_summary_page()


@pytest.mark.parametrize("target,tolerance,accepted", [
    (0.0, "0", True), (0.1, "0.001", True),
    (0.1, "0", False), (0.0, "-0.001", False),
])
def test_surface_tolerance_is_forwarded_and_zero_requires_contact(
    wizard, target, tolerance, accepted,
):
    controls, state, operations, _ = wizard
    state.target_surface_distance_m = target
    controls.apply_setup_state(state)
    controls.surface_distance_tolerance_field.setText(tolerance)
    assert not controls.surface_distance_tolerance_field.isReadOnly()
    assert controls.handle_test_surface_distance() is accepted
    if accepted:
        assert operations[-1][0].surface_tolerance_m == float(tolerance)
    else:
        assert not operations
