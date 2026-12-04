from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.inspection.setup.probe_refinement_session import (
    ProbeRefinementSession,
    RefinementMotionState,
    RefinementStage,
)
from fault_detector_spot.inspection.setup.probe_setup_motion import (
    ProbeSetupMotionCommandFactory,
)
from fault_detector_spot.manipulation.arm_motion_parameters import (
    ArmMotionParameters,
)
from probe_execution_fixtures import reference_setup


def setup():
    return reference_setup(target_distance=0.03, aligned_distance=0.10, direction_source="test")


def test_new_refinement_waits_for_ready_arm_candidate():
    session = ProbeRefinementSession.create(setup())

    assert not session.safe_approach_ready_seeded
    assert session.motion_states[RefinementStage.SAFE_APPROACH] is (
        RefinementMotionState.NOT_TESTED
    )


def test_ready_safe_approach_has_its_own_semantic_command():
    command = ProbeSetupMotionCommandFactory.ready_safe_approach()

    assert command.command_id is CommandID.READY_SAFE_APPROACH


def test_safe_approach_speed_is_faster_than_aligned_default():
    config = ArmMotionParameters()

    assert config.get("safe_approach_linear_speed_mps") > config.get(
        "motion.linear_speed_mps"
    )
    assert config.get("safe_approach_angular_speed_rad_s") > config.get(
        "motion.angular_speed_rad_s"
    )
