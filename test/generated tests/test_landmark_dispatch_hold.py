"""Landmark pose resets briefly hold normal dispatch without blocking cancel."""

from types import SimpleNamespace

import py_trees
import pytest
from py_trees.common import Status
from fault_detector_spot.application.commanding.localization_interlock import LocalizationInterlock

from fault_detector_spot.application.behaviour_tree.behaviours.command_manager import (
    CommandManager,
)
from fault_detector_spot.application.commanding.command_ids import CommandID


def command(command_id):
    return SimpleNamespace(command_id=command_id, request_id="", stamp=None)


@pytest.fixture
def rig():
    py_trees.blackboard.Blackboard.clear()
    steady = [100.0]
    ros = [42_000_000_000]
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=ros[0]),
    ))
    gate = LocalizationInterlock(lambda: True, clock=lambda: steady[0])
    manager = CommandManager(interlock=gate)
    manager.setup(node=node)
    manager.blackboard.command_tree_status = Status.SUCCESS
    previous = command(CommandID.SIT_DOWN)
    manager.blackboard.last_command = previous
    pending = [command(CommandID.STAND_UP), command(CommandID.READY_ARM)]
    manager.blackboard.command_buffer = pending.copy()

    yield SimpleNamespace(
        manager=manager, gate=gate, steady=steady, ros=ros,
        pending=pending, previous=previous,
    )

    manager.blackboard.unregister_all_keys()
    py_trees.blackboard.Blackboard.clear()


def test_hold_preserves_queue_previous_command_and_status(rig):
    assert rig.gate.correct(rig.gate.idle_generation(), lambda: None, 2.0)
    for stamp in (100.0, 100.5, 101.999):
        rig.steady[0] = stamp
        assert rig.manager.update() is Status.SUCCESS
        assert rig.manager.blackboard.command_buffer == rig.pending
        assert rig.manager.blackboard.last_command is rig.previous
        assert rig.manager.blackboard.command_tree_status is Status.SUCCESS
        assert all(item.stamp is None for item in rig.pending)
        assert "reset to settle" in rig.manager.feedback_message


def test_hold_expires_on_steady_deadline_even_with_paused_ros_clock(rig):
    assert rig.gate.correct(rig.gate.idle_generation(), lambda: None, 2.0)
    rig.manager.update()
    rig.steady[0] = 102.0

    assert rig.manager.update() is Status.SUCCESS
    assert rig.manager.blackboard.last_command is rig.pending[0]
    assert rig.manager.blackboard.command_buffer == rig.pending[1:]
    assert rig.manager.blackboard.command_tree_status is None
    assert rig.pending[0].stamp.sec == 42
    assert rig.pending[0].stamp.nanosec == 0
    assert rig.manager.feedback_message == ""
    assert rig.ros == [42_000_000_000]


@pytest.mark.parametrize("status", [Status.SUCCESS, Status.RUNNING])
def test_emergency_cancel_bypasses_active_reset_hold(rig, status):
    assert rig.gate.correct(rig.gate.idle_generation(), lambda: None, 2.0)
    emergency = command(CommandID.EMERGENCY_CANCEL)
    rig.manager.blackboard.command_buffer.append(emergency)
    rig.manager.blackboard.command_tree_status = status

    assert rig.manager.update() is Status.SUCCESS
    assert rig.manager.blackboard.command_buffer == []
    assert rig.manager.blackboard.last_command is emergency
    assert rig.manager.blackboard.command_tree_status is None
    assert emergency.stamp is not None
    assert all(item.stamp is None for item in rig.pending)


@pytest.mark.parametrize("deadline", [None, 0.0, 99.0, 100.0])
def test_missing_or_expired_hold_allows_normal_dispatch(rig, deadline):
    if deadline:
        rig.steady[0] = deadline - 1
        assert rig.gate.correct(rig.gate.idle_generation(), lambda: None, 1.0)
        rig.steady[0] = 100.0

    assert rig.manager.update() is Status.SUCCESS
    assert rig.manager.blackboard.last_command is rig.pending[0]
    assert rig.manager.blackboard.command_buffer == rig.pending[1:]
    assert rig.manager.blackboard.command_tree_status is None


def test_command_round_trip_invalidates_inflight_localization_work(rig):
    generation = rig.gate.idle_generation()
    rig.manager.update()
    assert rig.gate.idle_generation() is None
    rig.manager.blackboard.command_buffer.clear()
    rig.manager.blackboard.command_tree_status = Status.SUCCESS
    rig.manager.update()
    assert rig.gate.idle_generation() is not None
    assert not rig.gate.correct(generation, lambda: pytest.fail("stale correction"), 2.0)


def test_concurrent_publication_holds_queue_but_allows_cancel(rig):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    started, release = Event(), Event()

    def publish():
        started.set()
        assert release.wait(5)

    with ThreadPoolExecutor(max_workers=1) as pool:
        result = pool.submit(rig.gate.correct, rig.gate.idle_generation(), publish, 2.0)
        try:
            assert started.wait(2)
            rig.steady[0] += 10.0
            rig.manager.update()
            assert rig.manager.blackboard.command_buffer == rig.pending
            emergency = command(CommandID.EMERGENCY_CANCEL)
            rig.manager.blackboard.command_buffer.append(emergency)
            rig.manager.update()
            assert rig.manager.blackboard.last_command is emergency
        finally:
            release.set()
        assert result.result()
    rig.gate.finish_command()
    assert not rig.gate.begin_command()
    rig.steady[0] += 2.0
    assert rig.gate.begin_command()


def test_publication_failure_retains_hold_and_shutdown_invalidates_work(rig):
    def failure():
        raise RuntimeError("DDS delivery unknown")

    with pytest.raises(RuntimeError, match="delivery unknown"):
        rig.gate.correct(rig.gate.idle_generation(), failure, 2.0)
    rig.manager.update()
    assert rig.manager.blackboard.command_buffer == rig.pending
    rig.steady[0] += 2.0
    generation = rig.gate.idle_generation()
    rig.gate.close()
    assert not rig.gate.correct(generation, failure, 2.0)
    assert not rig.gate.begin_command()
    assert rig.gate.begin_command(cancel=True)


def test_lost_execution_idle_proof_blocks_pending_seed():
    idle = [True]
    gate = LocalizationInterlock(lambda: idle[0])
    generation = gate.idle_generation()
    idle[0] = False
    assert not gate.correct(generation, lambda: pytest.fail("missing idle proof"), 2.0)
