"""Tests for measured hand motion cached by ArmStateSource."""

import pytest

from fault_detector_spot.manipulation.arm_state_source import (
    ArmStowState,
)
from workflows.planning_safety.test_arm_state_source_force import (
    arm_state_source, manipulator_state as force_and_velocity_state,
)


def manipulator_state(
    *,
    velocity_present=True,
    linear=(0.0, 0.0, 0.0),
    angular=(0.0, 0.0, 0.0),
):
    return force_and_velocity_state(
        force_present=False,
        velocity_present=velocity_present,
        linear_velocity=linear,
        angular_velocity=angular,
    )


def test_source_caches_measured_vision_frame_hand_velocity():
    clock, node, source = arm_state_source()

    clock.now = 1.25
    node.callback(
        manipulator_state(
            linear=(0.03, 0.04, 0.0),
            angular=(0.0, 0.0, 0.12),
        )
    )

    assert source.stow_state() is ArmStowState.DEPLOYED
    sample = source.hand_velocity_sample()

    assert sample.received_at == pytest.approx(1.25)
    assert sample.linear_speed_mps == pytest.approx(0.05)
    assert sample.angular_speed_rad_s == pytest.approx(0.12)


def test_source_does_not_reuse_velocity_when_latest_field_is_absent():
    clock, node, source = arm_state_source()

    node.callback(
        manipulator_state(
            linear=(0.01, 0.0, 0.0),
        )
    )
    assert source.hand_velocity_sample() is not None

    clock.now = 0.1
    node.callback(
        manipulator_state(
            velocity_present=False,
        )
    )

    assert source.hand_velocity_sample() is None


def test_velocity_sample_becomes_unavailable_when_state_is_stale():
    clock, node, source = arm_state_source(stale_after_sec=1.0)

    node.callback(manipulator_state())
    assert source.hand_velocity_sample() is not None

    clock.now = 1.01

    assert source.hand_velocity_sample() is None
    assert source.stow_state() is None
    assert source.is_stale()
