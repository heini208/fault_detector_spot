"""Reached alignment and explicit depth approval remain distinct in the UI."""

import pytest
from fault_detector_msgs.msg import ProbeSetupIntent
from workflows.point_teaching.test_probe_surface_navigation import application, wizard


@pytest.mark.parametrize("outcome,expected", [
    ("approved", "READY."),
    ("rejected", "NOT READY."),
    ("pending", "CHECK REQUIRED."),
])
def test_alignment_ui_reports_authoritative_depth_readiness(wizard, outcome, expected):
    controls, state, *_ = wizard
    state.surface_alignment_approved = outcome == "approved"
    if outcome == "rejected":
        state.operation = ProbeSetupIntent.OPERATION_APPROVE_ALIGNED_POSE
        state.state = state.STATE_FAILED
        state.detail = "No fresh depth at reached pose"
    controls.apply_setup_state(state)

    assert expected in controls.refinement_dialog.alignment_depth_readiness_label.text()
    if outcome == "rejected":
        assert state.detail in controls.refinement_dialog.alignment_depth_readiness_label.text()
