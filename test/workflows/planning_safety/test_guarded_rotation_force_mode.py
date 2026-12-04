"""Guarded rotation-only force handling regression tests."""

import math

from geometry_msgs.msg import PoseStamped

from fault_detector_spot.manipulation.arm_movement_result import (
    ArmMovementOutcome,
    ArmMovementUpdate,
)
from fault_detector_spot.manipulation.arm_state_source import (
    HandForceSample,
    HandVelocitySample,
)
from fault_detector_spot.manipulation.probe_motion_planner import (
    ProbeMotionPlan,
)


from workflows.planning_safety.test_guarded_arm_movement_executor import (
    FakeArmStateSource, GoalDriver, ImmediateBaseline, execution as guarded_execution,
)


class RecordingForcePolicy:

    consecutive_samples = 2

    def __init__(self, threshold_n=5.0):
        self.threshold_n = threshold_n
        self.calls = []

    def threshold_for(self, linear_speed_mps, angular_speed_rad_s=0.0):
        self.calls.append((linear_speed_mps, angular_speed_rad_s))
        return self.threshold_n


def pose(yaw=0.0):
    result = PoseStamped()
    result.header.frame_id = "body"
    result.pose.orientation.z = math.sin(yaw * 0.5)
    result.pose.orientation.w = math.cos(yaw * 0.5)
    return result


def rotation_plan():
    return ProbeMotionPlan(
        duration_sec=2.0,
        current_hand=pose(),
        target_hand=pose(yaw=0.25),
        direction_x=0.0,
        direction_y=0.0,
        direction_z=0.0,
        linear_speed_mps=0.0,
        angular_speed_rad_s=0.5,
        translational_motion=False,
        direction_frame="body",
    )


def execution(state, driver, policy):
    return guarded_execution(state, driver, lambda: 0.0, pose(), force_policy=policy)


def test_rotation_threshold_receives_angular_speed():
    state = FakeArmStateSource()
    driver = GoalDriver()
    policy = RecordingForcePolicy()
    guard = execution(state, driver, policy)

    started = guard.start(rotation_plan)

    assert started.outcome is ArmMovementOutcome.RUNNING
    assert policy.calls == [(0.0, 0.5)]


def test_rotation_self_load_below_angular_threshold_does_not_trigger_contact():
    state = FakeArmStateSource()
    driver = GoalDriver()
    guard = execution(state, driver, RecordingForcePolicy(threshold_n=5.0))

    guard.start(rotation_plan)
    for received_at in (0.1, 0.2):
        state.sample = HandForceSample(received_at, 5.32, 2.0, 3.0)
        guard.observe_force_sample(state.sample)
        assert guard.poll().outcome is ArmMovementOutcome.RUNNING
    assert driver.cancel_count == 0
    assert driver.stop_count == 0


def test_rotation_force_is_suppressed_while_hand_is_still_rotating():
    state = FakeArmStateSource()
    driver = GoalDriver()
    guard = execution(state, driver, RecordingForcePolicy(threshold_n=5.0))

    guard.start(rotation_plan)
    for received_at in (0.1, 0.2):
        state.velocity = HandVelocitySample(
            received_at,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.29,
        )
        state.sample = HandForceSample(
            received_at=received_at,
            x_n=7.0,
            y_n=2.0,
            z_n=3.0,
        )
        guard.observe_force_sample(state.sample)

    assert driver.cancel_count == 0
    assert driver.stop_count == 0
    assert guard._self_motion_suppression_count == 2


def test_rotation_force_triggers_after_measured_rotation_stalls():
    state = FakeArmStateSource()
    driver = GoalDriver()
    guard = execution(state, driver, RecordingForcePolicy(threshold_n=5.0))

    guard.start(rotation_plan)

    state.velocity = HandVelocitySample(
        0.1,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.29,
    )
    state.sample = HandForceSample(
        received_at=0.1,
        x_n=7.0,
        y_n=2.0,
        z_n=3.0,
    )
    guard.observe_force_sample(state.sample)

    for received_at in (0.2, 0.3):
        state.velocity = HandVelocitySample(
            received_at,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        )
        state.sample = HandForceSample(
            received_at=received_at,
            x_n=7.0,
            y_n=2.0,
            z_n=3.0,
        )
        guard.observe_force_sample(state.sample)

    assert driver.cancel_count == 1
    assert driver.stop_count == 1


def test_rotation_hard_limit_is_never_suppressed_by_motion():
    state = FakeArmStateSource()
    driver = GoalDriver()
    guard = execution(state, driver, RecordingForcePolicy(threshold_n=5.0))

    guard.start(rotation_plan)
    state.velocity = HandVelocitySample(
        0.1,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.29,
    )
    state.sample = HandForceSample(
        received_at=0.1,
        x_n=22.0,
        y_n=2.0,
        z_n=3.0,
    )
    guard.observe_force_sample(state.sample)

    assert driver.cancel_count == 1
    assert driver.stop_count == 1
    assert guard._self_motion_suppression_count == 0


def test_successful_rotation_finishes_without_arm_stop():
    state = FakeArmStateSource()
    driver = GoalDriver()
    guard = execution(state, driver, RecordingForcePolicy())

    guard.start(rotation_plan)
    state.sample = HandForceSample(
        received_at=0.1,
        x_n=1.5,
        y_n=2.0,
        z_n=3.0,
    )
    guard.observe_force_sample(state.sample)
    driver.updates.append(
        ArmMovementUpdate(ArmMovementOutcome.SUCCESS, "Succeeded")
    )

    finished = guard.poll()

    assert finished.outcome is ArmMovementOutcome.SUCCESS
    assert "orientation threshold 5.00 N" in finished.detail
    assert driver.stop_count == 0
    assert driver.cancel_count == 0
    assert not guard.active


def test_rotation_contact_uses_total_delta_and_does_not_retreat():
    state = FakeArmStateSource()
    driver = GoalDriver()
    guard = execution(state, driver, RecordingForcePolicy())

    guard.start(rotation_plan)
    state.sample = HandForceSample(
        received_at=0.1,
        x_n=7.0,
        y_n=2.0,
        z_n=3.0,
    )
    guard.observe_force_sample(state.sample)
    assert guard.poll().outcome is ArmMovementOutcome.RUNNING

    state.sample = HandForceSample(
        received_at=0.2,
        x_n=7.0,
        y_n=2.0,
        z_n=3.0,
    )
    guard.observe_force_sample(state.sample)
    stopping = guard.poll()

    assert stopping.outcome is ArmMovementOutcome.RUNNING
    assert driver.cancel_count == 1
    assert driver.stop_count == 1
    assert "arm_stop" in driver.started_goals[-1]

    driver.stop_updates.append(
        ArmMovementUpdate(ArmMovementOutcome.SUCCESS, "Stopped")
    )
    assert guard.poll().outcome is ArmMovementOutcome.RUNNING
    state.velocity = HandVelocitySample(
        0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    )
    assert guard.poll().outcome is ArmMovementOutcome.RUNNING
    state.velocity = HandVelocitySample(
        0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    )
    finished = guard.poll()

    assert finished.outcome is ArmMovementOutcome.CONTACT
    assert "total end-effector force delta" in finished.detail
    assert "orientation threshold 5.00 N" in finished.detail
    assert all(
        not isinstance(goal, tuple) or goal[0] != "retreat"
        for goal in driver.started_goals
    )
    assert not guard.active
