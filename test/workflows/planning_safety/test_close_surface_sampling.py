"""Post-settle acquisition must recover from noise without admitting bad depth."""

from types import SimpleNamespace
from dataclasses import replace
import math

import pytest

from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.manipulation.commands.move_close_to_surface_command import (
    MoveCloseToSurfaceCommand,
)
from fault_detector_spot.manipulation.arm_movement_result import (
    ArmMovementOutcome, ArmMovementUpdate,
)
from fault_detector_spot.manipulation.move_close_to_surface_execution import (
    MoveCloseToSurfaceConfig, MoveCloseToSurfaceExecution, MoveCloseToSurfaceOutcome,
)
from fault_detector_spot.inspection.sensing.probe_surface_source import SensorTipPoseSample
from workflows.planning_safety.test_live_surface_distance import distance_sample, fitted_plane
from workflows.inspection_execution.test_move_close_to_surface_recovery import FakeExecutor, pose, stamped
from fault_detector_spot.shared.geometry.models import Vector3Data
from fault_detector_spot.shared.geometry.rotation import quaternion_from_euler


def sampling_execution():
    state = SimpleNamespace(now=10.0, samples=(), requests=[])

    def read_samples(_reference_pose, _expected_distance, **options):
        state.requests.append(options)
        return state.samples

    executor = FakeExecutor()
    action = MoveCloseToSurfaceExecution(
        executor,
        SimpleNamespace(
            active_attachment=lambda: ("probe", 1),
            sensor_tip_distance_samples=read_samples,
            sensor_tip_pose_snapshot=lambda *args, **kwargs: (pose(), pose(), pose()),
            pose_acquisition_cutoff=lambda delay_sec=0.0: state.now + delay_sec,
            sensor_tip_pose_sample=lambda *args, **kwargs: SensorTipPoseSample(
                state.now, pose(), pose(), pose(),
            ),
            observation_view=lambda *args, **kwargs: SimpleNamespace(
                visible=True, target_plane_probe=fitted_plane(0.08),
            ),
        ),
        MoveCloseToSurfaceConfig(), monotonic_clock=lambda: state.now,
    )
    action._current_probe_pose = lambda: pose()
    action.start(MoveCloseToSurfaceCommand(
        CommandID.MOVE_CLOSE_TO_SURFACE, stamp=object(), target_surface_distance_m=0.03,
    ))
    return action, state, executor


def samples(start, distances):
    return tuple(
        distance_sample(value, start + index * 0.3, surface_plane_probe=fitted_plane(value))
        for index, value in enumerate(distances)
    )


def poll_at(action, state, *times):
    for instant in times:
        state.now = instant
        outcome = action.poll()
    return outcome


def settle_initial_pose(action, state):
    assert poll_at(action, state, 10.5, 10.7, 10.9) is MoveCloseToSurfaceOutcome.RUNNING


def test_initial_settle_excludes_earlier_frames_without_using_sampling_budget():
    action, state, executor = sampling_execution()
    state.now = 10.49

    assert action.poll() is MoveCloseToSurfaceOutcome.RUNNING
    assert not state.requests
    assert not executor.guarded_calls

    state.now = 10.5
    assert action.poll() is MoveCloseToSurfaceOutcome.RUNNING
    assert not state.requests
    assert not executor.guarded_calls
    assert poll_at(action, state, 10.7, 10.9) is MoveCloseToSurfaceOutcome.RUNNING
    assert state.requests[-1]["receipt_not_before"] == pytest.approx(10.5)
    assert state.requests[-1]["maximum_latest_age_sec"] == pytest.approx(3.0)
    assert action._measurement._phase_start == pytest.approx(10.9)


def test_later_stable_window_can_start_approach_after_old_three_second_budget():
    action, state, executor = sampling_execution()
    settle_initial_pose(action, state)
    noisy = samples(10.6, [0.08, 0.10, 0.08, 0.10, 0.08])
    state.samples = noisy
    state.now = 11.8

    assert action.poll() is MoveCloseToSurfaceOutcome.RUNNING
    assert "unstable" in action.feedback_message
    assert not executor.guarded_calls

    state.samples = noisy + samples(13.6, [0.079, 0.080, 0.081, 0.080, 0.079])
    assert poll_at(action, state, 14.8, 15.0, 15.2) is MoveCloseToSurfaceOutcome.RUNNING
    assert action._phase == "approach"
    assert len(executor.guarded_calls) == 1
    target = executor.guarded_calls[0][0][0].pose
    assert target.position.x == pytest.approx(0.05)
    options = executor.guarded_calls[0][1]
    assert options["planning_frame_position_tolerance_m"] == pytest.approx(0.001)
    assert options["planning_frame_orientation_tolerance_rad"] == pytest.approx(math.radians(0.2))


def test_persistent_instability_still_fails_without_submitting_arm_motion():
    action, state, executor = sampling_execution()
    settle_initial_pose(action, state)
    state.samples = samples(15.3, [0.08, 0.10, 0.08, 0.10, 0.08])
    state.now = 16.89
    assert action.poll() is MoveCloseToSurfaceOutcome.RUNNING

    state.now = 16.91
    assert action.poll() is MoveCloseToSurfaceOutcome.FAILURE
    assert "unstable" in action.feedback_message
    assert "20.00 mm" in action.feedback_message
    assert "5.00 mm" in action.feedback_message
    assert not executor.guarded_calls
    assert not executor.probe_calls


def test_stale_source_cannot_reuse_accumulated_samples_to_start_motion():
    action, state, executor = sampling_execution()
    settle_initial_pose(action, state)
    action._measurement._samples = {
        sample.stamp_seconds: sample
        for sample in samples(10.6, [0.08] * 5)
    }

    def stale(*_args, **_options):
        raise ValueError("Newest valid surface-distance frame is stale")

    action.surface_source.sensor_tip_distance_samples = stale
    state.now = 11.0
    action.poll()
    state.now = 16.91
    assert action.poll() is MoveCloseToSurfaceOutcome.FAILURE
    assert "stale" in action.feedback_message
    assert not executor.guarded_calls


@pytest.mark.parametrize("settled", [False, True])
@pytest.mark.parametrize("change", [
    "body_transform_unavailable", "body_position", "body_orientation",
    "attachment_revision", "attachment_sensor", "attachment_unavailable",
])
def test_invalid_measurement_reference_prohibits_approach_recovery(change, settled):
    action, state, executor = sampling_execution()
    settle_initial_pose(action, state)
    state.samples = samples(10.6, [0.08] * 5)
    assert poll_at(action, state, 11.8) is MoveCloseToSurfaceOutcome.RUNNING
    assert action._phase == "approach"
    assert len(executor.guarded_calls) == 1

    if settled:
        executor.active = False
        executor.poll = lambda: ArmMovementUpdate(ArmMovementOutcome.SUCCESS, "completed")
        assert action.poll() is MoveCloseToSurfaceOutcome.RUNNING
        assert action._phase == "settling"

    def unavailable(*_args, **_kwargs):
        raise ValueError("measurement reference unavailable")

    if change == "body_transform_unavailable":
        executor.probe_motion_planner.current_pose = unavailable
    elif change in {"body_position", "body_orientation"}:
        body = (pose(x=0.0201) if change == "body_position" else pose(
            orientation=quaternion_from_euler("z", math.radians(2.1)),
        ))
        executor.probe_motion_planner.current_pose = lambda *_args: stamped(body)
    elif change == "attachment_revision":
        action.surface_source.active_attachment = lambda: ("probe", 2)
    elif change == "attachment_sensor":
        action.surface_source.active_attachment = lambda: ("different_probe", 1)
    else:
        action.surface_source.active_attachment = unavailable

    assert action.poll() is MoveCloseToSurfaceOutcome.FAILURE
    assert action.failure_outcome is ArmMovementOutcome.RECOVERY_FAILED
    assert not action.active
    assert len(executor.guarded_calls) == 1
    assert not executor.probe_calls
    assert executor.cancel_count == (0 if settled else 1)


@pytest.mark.parametrize("settled", [False, True])
def test_body_compliance_above_ten_millimeters_does_not_invalidate_approach(settled):
    action, state, executor = sampling_execution()
    settle_initial_pose(action, state)
    state.samples = samples(10.6, [0.08] * 5)
    assert poll_at(action, state, 11.8) is MoveCloseToSurfaceOutcome.RUNNING
    executor.poll = lambda: ArmMovementUpdate(ArmMovementOutcome.RUNNING, "moving")
    if settled:
        executor.active = False
        action._handle_approach_update(ArmMovementUpdate(ArmMovementOutcome.SUCCESS, "completed"))
        assert action._phase == "settling"
    original_current_pose = executor.probe_motion_planner.current_pose
    executor.probe_motion_planner.current_pose = lambda frame, controlled: (
        stamped(pose(x=0.01004, orientation=quaternion_from_euler("z", math.radians(0.07))))
        if controlled == "body" else original_current_pose(frame, controlled)
    )

    assert action.poll() is MoveCloseToSurfaceOutcome.RUNNING
    assert action.active
    assert len(executor.guarded_calls) == 1
    assert not executor.probe_calls
    assert executor.cancel_count == 0
    assert action.config.reference_position_tolerance_m == pytest.approx(0.010)


def test_consistently_misaligned_measurement_cannot_start_surface_approach():
    action, state, executor = sampling_execution()
    settle_initial_pose(action, state)
    angle = math.radians(10.1)
    plane = replace(fitted_plane(0.08), normal=Vector3Data(
        -math.cos(angle), math.sin(angle), 0.0,
    ))
    distance = plane.signed_distance(Vector3Data.zero())
    state.samples = tuple(
        distance_sample(distance, 10.6 + index * 0.3, surface_plane_probe=plane)
        for index in range(5)
    )
    assert poll_at(action, state, 11.8) is MoveCloseToSurfaceOutcome.FAILURE
    assert action._measurement.result is not None
    assert "not aligned" in action.feedback_message
    assert "10.10 deg > 10.00 deg" in action.feedback_message
    assert not executor.guarded_calls
    assert not executor.probe_calls


@pytest.mark.parametrize("initial_angle, expected", [
    (5.12, MoveCloseToSurfaceOutcome.RUNNING),
    (8.9, MoveCloseToSurfaceOutcome.RUNNING),
    (9.85, MoveCloseToSurfaceOutcome.FAILURE),
])
def test_surface_approach_reserves_alignment_margin_before_moving(initial_angle, expected):
    action, state, executor = sampling_execution()
    settle_initial_pose(action, state)
    angle = math.radians(initial_angle)
    plane = replace(fitted_plane(0.08), normal=Vector3Data(
        -math.cos(angle), math.sin(angle), 0.0,
    ))
    distance = plane.signed_distance(Vector3Data.zero())
    state.samples = tuple(
        distance_sample(distance, 10.6 + index * 0.3, surface_plane_probe=plane)
        for index in range(5)
    )

    assert poll_at(action, state, 11.8) is expected
    assert action.config.maximum_axis_error_rad == pytest.approx(math.radians(5.0))
    assert action.config.maximum_approach_axis_error_rad == pytest.approx(math.radians(10.0))
    if expected is MoveCloseToSurfaceOutcome.FAILURE:
        assert "9.85 deg, required at most 9.00 deg" in action.feedback_message
        assert "10.00 deg safety limit, 1.00 deg reserved" in action.feedback_message
        assert "orient sensor tip to surface again before approaching" in action.feedback_message
        assert not executor.guarded_calls
    else:
        assert len(executor.guarded_calls) == 1
    assert not executor.probe_calls


def test_approach_allowance_does_not_admit_inconsistent_measurement_normals():
    action, state, executor = sampling_execution()
    settle_initial_pose(action, state)
    state.samples = tuple(
        distance_sample(
            0.08 * math.cos(math.radians(angle)), 15.3 + index * 0.3,
            surface_plane_probe=replace(fitted_plane(0.08), normal=Vector3Data(
                -math.cos(math.radians(angle)), math.sin(math.radians(angle)), 0.0,
            )),
        )
        for index, angle in enumerate((-6.0, 6.0, -6.0, 6.0, 0.0))
    )

    assert poll_at(action, state, 16.91) is MoveCloseToSurfaceOutcome.FAILURE
    assert "surface normals are unstable" in action.feedback_message
    assert not executor.guarded_calls
    assert not executor.probe_calls
