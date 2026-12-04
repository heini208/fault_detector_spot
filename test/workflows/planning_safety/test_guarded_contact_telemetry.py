"""Regression tests for fail-open guarded contact telemetry."""

from fault_detector_spot.manipulation.arm_movement_result import ArmMovementOutcome
from fault_detector_spot.manipulation.arm_state_source import HandForceSample
from workflows.planning_safety.test_guarded_arm_movement_executor import (
    ManualClock, FakeArmStateSource as ArmState, ImmediateBaseline as Baseline,
    GoalDriver as Driver, execution as guarded_execution, plan, pose,
)


class Policy:
    consecutive_samples = 2

    @staticmethod
    def threshold_for(_speed):
        return 5.0


class Telemetry:

    def __init__(self, fail=False):
        self.fail = fail
        self.begin_count = 0
        self.observations = []

    def begin_movement(self):
        self.begin_count += 1
        if self.fail:
            raise RuntimeError("telemetry unavailable")
        return self.begin_count

    def observe(self, **values):
        if self.fail:
            raise RuntimeError("telemetry failed")
        self.observations.append(values)


def execution(state, driver, clock, telemetry):
    return guarded_execution(
        state, driver, clock, pose(0.004),
        force_policy=Policy(), contact_telemetry=telemetry,
    )


def test_guard_emits_shadow_observation_for_each_fresh_force_sample():
    clock = ManualClock()
    state = ArmState()
    driver = Driver()
    telemetry = Telemetry()
    guard = execution(state, driver, clock, telemetry)

    assert guard.start(plan).outcome is ArmMovementOutcome.RUNNING

    clock.now = 0.1
    state.sample = HandForceSample(
        received_at=0.1,
        x_n=2.0,
        y_n=2.0,
        z_n=3.0,
    )
    guard.observe_force_sample(state.sample)
    update = guard.poll()

    assert update.outcome is ArmMovementOutcome.RUNNING
    assert driver.cancel_count == 0
    assert telemetry.begin_count == 1
    assert len(telemetry.observations) == 1
    observation = telemetry.observations[0]
    assert observation["movement_sequence"] == 1
    assert observation["elapsed_sec"] == 0.1
    assert observation["phase"] == "moving"
    assert observation["force_sample"] is state.sample
    assert observation["current_hand"].pose.position.x == 0.004
    assert observation["contact_evidence"] is not None
    assert observation["authoritative_contact_count"] == 0
    assert observation["authoritative_decision"] == "below_threshold"
    assert not observation["self_motion_suppressed"]


def test_hard_force_limit_is_recorded_as_authoritative_decision():
    clock = ManualClock()
    state = ArmState()
    driver = Driver()
    telemetry = Telemetry()
    guard = execution(state, driver, clock, telemetry)

    assert guard.start(plan).outcome is ArmMovementOutcome.RUNNING

    clock.now = 0.1
    state.sample = HandForceSample(0.1, -20.0, 2.0, 3.0)
    guard.observe_force_sample(state.sample)

    observation = telemetry.observations[-1]
    assert observation["authoritative_decision"] == "hard_force_limit"
    assert observation["authoritative_contact_count"] == 0
    assert not observation["self_motion_suppressed"]


def test_telemetry_failure_cannot_change_guard_decision():
    clock = ManualClock()
    state = ArmState()
    driver = Driver()
    guard = execution(state, driver, clock, Telemetry(fail=True))

    assert guard.start(plan).outcome is ArmMovementOutcome.RUNNING

    clock.now = 0.1
    state.sample = HandForceSample(
        received_at=0.1,
        x_n=2.0,
        y_n=2.0,
        z_n=3.0,
    )
    guard.observe_force_sample(state.sample)
    update = guard.poll()

    assert update.outcome is ArmMovementOutcome.RUNNING
    assert driver.cancel_count == 0
