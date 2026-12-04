"""Orientation changes the candidate rotation without inventing candidate reach."""

import pytest

from fault_detector_spot.application.commanding.request_identity import new_request_id
from fault_detector_spot.inspection.setup.probe_refinement_session import (
    PendingRefinementMotion, ProbeRefinementSession, RefinementMotionState, RefinementStage,
)
from fault_detector_spot.shared.geometry.models import QuaternionData
from workflows.point_teaching.test_probe_refinement_session import calculated_setup, pose


@pytest.mark.parametrize("prior,preserve_reached,expected", [
    pytest.param(RefinementMotionState.NOT_TESTED, False, RefinementMotionState.ORIENTED,
                 id="orientation-before-candidate"),
    pytest.param(RefinementMotionState.FAILED, False, RefinementMotionState.FAILED,
                 id="failed-candidate-stays-failed"),
    pytest.param(RefinementMotionState.REACHED, False, RefinementMotionState.REACHED,
                 id="reached-candidate-without-preserve-flag"),
    pytest.param(RefinementMotionState.REACHED, True, RefinementMotionState.REACHED,
                 id="reached-candidate-with-preserve-flag"),
])
def test_orientation_preserves_candidate_position_and_prior_reach(prior, preserve_reached, expected):
    setup = calculated_setup()
    setup.aligned_preapproach_pose_object.orientation = QuaternionData(0., 0., 1., 0.)
    session = ProbeRefinementSession.create(setup)
    assert not session.alignment_orientation_established
    session.seed_safe_approach_from_current_pose(pose(.30))
    candidate = session.candidate_pose(RefinementStage.ALIGNMENT)
    if prior is RefinementMotionState.REACHED:
        arrival = PendingRefinementMotion(
            new_request_id(), RefinementStage.ALIGNMENT, "move candidate", candidate,
            updates_candidate=not preserve_reached,
        )
        session.begin_motion(arrival)
        session.complete_motion(arrival.request_id, candidate)
        assert session.alignment_candidate_reached
    else:
        session.motion_states[RefinementStage.ALIGNMENT] = prior

    request_id = new_request_id()
    achieved = pose(.30, orientation=QuaternionData(0., 1., 0., 0.))
    session.begin_motion(PendingRefinementMotion(
        request_id=request_id, stage=RefinementStage.ALIGNMENT,
        purpose="surface orientation", target_pose_object=achieved,
        updates_candidate=True, verify_achieved_pose=False,
        previous_motion_state=prior if prior is RefinementMotionState.FAILED else None,
        preserve_reached_state=preserve_reached,
    ))
    session.complete_alignment_orientation(request_id, achieved)

    updated = session.candidate_pose(RefinementStage.ALIGNMENT)
    assert updated.position == candidate.position
    assert updated.orientation == achieved.orientation
    assert session.alignment_orientation_established
    assert session.pending_motion is None
    assert session.motion_states[RefinementStage.ALIGNMENT] is expected
    assert session.alignment_candidate_reached is (prior is RefinementMotionState.REACHED)
