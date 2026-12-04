"""Tests for command dispatch with a static or rewound ROS clock."""

from types import SimpleNamespace

import pytest
from py_trees.common import Status

from fault_detector_spot.application.commanding.command_ids import (
    CommandID,
)
from fault_detector_spot.application.behaviour_tree.behaviours.command_manager import (
    CommandManager,
)
from fault_detector_spot.application.behaviour_tree.behaviours.new_command_guard import (
    NewCommandGuard,
)


class FakeClock:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds

    def now(self):
        return SimpleNamespace(nanoseconds=self.nanoseconds)


class FakeNode:
    def __init__(self, nanoseconds):
        self.clock = FakeClock(nanoseconds)

    def get_clock(self):
        return self.clock


class FakeManagerBlackboard:
    def __init__(self, commands):
        self.command_buffer = list(commands)
        self.command_tree_status = Status.SUCCESS
        self.last_command = None


class FakeGuardBlackboard:
    def __init__(self):
        self.last_command = None
        self.last_processed_command = None

    def exists(self, key):
        return getattr(self, key, None) is not None


def make_command(command_id, request_id=""):
    return SimpleNamespace(
        command_id=command_id,
        request_id=request_id,
        stamp=None,
    )


def stamp_nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@pytest.mark.parametrize("second_clock_ns", [42_000_000_000, 20_000_000_000],
                         ids=["static-clock", "rewound-clock"])
def test_dispatch_stamps_advance_and_guard_accepts_each_command(second_clock_ns):
    commands = [make_command(CommandID.STAND_UP), make_command(CommandID.READY_ARM)]
    manager = CommandManager()
    manager.node = FakeNode(42_000_000_000)
    manager.blackboard = FakeManagerBlackboard(commands)
    manager._last_dispatch_stamp_nanoseconds = -1
    guard = NewCommandGuard()
    guard.blackboard = FakeGuardBlackboard()

    for now, command in zip((42_000_000_000, second_clock_ns), commands):
        manager.node.clock.nanoseconds = now
        manager.blackboard.command_tree_status = Status.SUCCESS
        assert manager.update() == Status.SUCCESS
        assert manager.blackboard.last_command is command
        assert manager.blackboard.command_tree_status is None
        guard.blackboard.last_command = command
        assert guard.update() == Status.SUCCESS
    assert stamp_nanoseconds(commands[1].stamp) == stamp_nanoseconds(commands[0].stamp) + 1


def test_failure_discards_remaining_internal_commands_only():
    failed_request_id = "00000000-0000-4000-8000-000000000001"
    next_request_id = "00000000-0000-4000-8000-000000000002"
    commands = [
        make_command(CommandID.WAIT_TIME, failed_request_id),
        make_command(CommandID.STOW_ARM, next_request_id),
    ]
    manager = CommandManager()
    manager.node = FakeNode(42_000_000_000)
    manager.blackboard = FakeManagerBlackboard(commands)
    manager.blackboard.command_tree_status = Status.FAILURE
    manager.blackboard.last_command = make_command(
        CommandID.MOVE_ARM_TO_TAG,
        failed_request_id,
    )

    assert manager.update() == Status.SUCCESS
    assert manager.blackboard.command_buffer == []
    assert (
        manager.blackboard.last_command.request_id
        == next_request_id
    )
