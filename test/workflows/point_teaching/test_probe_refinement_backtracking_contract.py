"""Preparing an earlier stage invalidates later reach before the command boundary."""

import pytest
from fault_detector_spot.inspection.setup.probe_refinement_session import RefinementMotionState, RefinementStage
from fault_detector_spot.inspection.setup.probe_setup_motion import ProbeMotionKind, ProbeMotionRequest
from workflows.point_teaching.test_pre_approach_path import begin_setup
from workflows.point_teaching.test_probe_setup_coordinator import coordinator


@pytest.mark.parametrize("kind,alignment_state", [
    (ProbeMotionKind.MOVE_SAFE_APPROACH, RefinementMotionState.NOT_TESTED),
    (ProbeMotionKind.MOVE_ALIGNED_PREAPPROACH, RefinementMotionState.REACHED),
])
def test_preparing_motion_invalidates_only_downstream_reach(tmp_path, monkeypatch, kind, alignment_state):
    probe, commands = coordinator(tmp_path)
    state = begin_setup(probe, commands, approved=True)
    draft = probe._selected_draft(state.context)
    assert all(value is RefinementMotionState.REACHED for value in draft.refinement.motion_states.values())
    observed = []
    prepare = probe.setup_coordinator.prepare_command

    def record_states(*args, **kwargs):
        observed.append(dict(draft.refinement.motion_states))
        return prepare(*args, **kwargs)

    monkeypatch.setattr(probe.setup_coordinator, "prepare_command", record_states)
    probe.prepare_motion(state.context, ProbeMotionRequest(kind))

    assert observed == [{
        RefinementStage.SAFE_APPROACH: RefinementMotionState.REACHED,
        RefinementStage.ALIGNMENT: alignment_state,
        RefinementStage.PROBE: RefinementMotionState.NOT_TESTED,
    }]
