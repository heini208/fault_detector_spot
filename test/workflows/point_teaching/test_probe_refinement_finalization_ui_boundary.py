"""Save and discard intents reach the finalization action with their distinct modes."""

import pytest
from fault_detector_msgs.action import FinalizeProbeRefinement
from workflows.point_teaching.test_probe_setup_client_preview_lifecycle import client
from workflows.point_teaching.test_probe_surface_navigation import application, wizard, status


@pytest.mark.parametrize("save_requested,mode", [
    (False, FinalizeProbeRefinement.Goal.MODE_RETRACT_WITHOUT_SAVING),
    (True, FinalizeProbeRefinement.Goal.MODE_SAVE_AND_RETRACT),
])
def test_finalization_buttons_submit_the_selected_action_mode(wizard, client, save_requested, mode):
    controls, state, *_ = wizard
    client.context_id = state.context_id
    controls.ui.execute_probe_refinement_finalization = client.finalize_refinement
    if save_requested:
        assert controls.handle_test_surface_distance()
        controls.handle_application_state(status(controls))
        assert controls.handle_refinement_next()
        controls.approve_and_retract_button.click()
    else:
        controls.retract_without_saving_button.click()

    (goal, _), = client._finalization_client.requests
    assert goal.mode == mode
    assert goal.context_id == state.context_id
    assert goal.client_id == "ui"
    assert goal.probe_point_id == ("surface-point" if save_requested else "")
    assert not client._motion_client.requests
