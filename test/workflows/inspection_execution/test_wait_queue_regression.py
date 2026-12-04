"""Regression tests for hardware-free waits and semantic queue reporting."""

from collections import deque
from types import SimpleNamespace

from fault_detector_msgs.msg import CommandStatus
from py_trees.common import Status
from std_msgs.msg import Bool

from fault_detector_spot.application.behaviour_tree.behaviours.wait_for_duration import (
    WaitForDuration,
)
from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.application.commanding.semantic_command import (
    SemanticCommand,
)
from workflows.inspection_execution.test_semantic_record_manager import RecordManagerHarness
from fault_detector_spot.application.recording.recorded_step import RecordedStep


class FakeClock:
    def __init__(self):
        self.value = 0.0

    def __call__(self):
        return self.value

    def advance(self, seconds):
        self.value += seconds


def playback_success(request_id, buffered_command_count):
    message = CommandStatus()
    message.request_id = request_id
    message.command_id = CommandID.WAIT_TIME.value
    message.state = CommandStatus.STATE_SUCCEEDED
    message.execution_idle = True
    message.buffered_command_count = buffered_command_count
    return message


def test_wait_keeps_deadline_on_reinitialization_but_next_request_gets_a_new_deadline():
    clock = FakeClock()
    wait = WaitForDuration(monotonic_clock=clock)
    wait.blackboard = SimpleNamespace(last_command=SimpleNamespace(
        request_id="00000000-0000-4000-8000-000000000001", duration=2.0,
    ))
    wait.initialise()
    assert wait.update() == Status.RUNNING
    clock.advance(1.0)
    wait.initialise()
    clock.advance(1.1)
    assert wait.update() == Status.SUCCESS

    wait.blackboard.last_command = SimpleNamespace(
        request_id="00000000-0000-4000-8000-000000000002", duration=1.0,
    )
    wait.initialise()
    assert wait.update() == Status.RUNNING
    clock.advance(1.1)
    assert wait.update() == Status.SUCCESS


def test_playback_advances_on_controller_success_even_with_queue_depth():
    manager = RecordManagerHarness()
    manager._playback_commands = deque([
        RecordedStep(SemanticCommand(
            command_id=CommandID.WAIT_TIME,
            wait_time=1.0,
        )),
        RecordedStep(SemanticCommand(
            command_id=CommandID.WAIT_TIME,
            wait_time=1.0,
        )),
    ])
    manager._playback_name = "two_waits"

    manager._dispatch_next_playback_command()
    first_request_id = manager._playback_request_id

    assert manager.handle_playback_status(
        playback_success(first_request_id, 2)
    ) is True
    assert len(manager.command_submission_pub.messages) == 2
    second_request_id = manager._playback_request_id
    assert second_request_id != first_request_id

    assert manager.handle_playback_status(
        playback_success(second_request_id, 1)
    ) is True
    assert manager._playback_request_id == ""
    assert manager._playback_commands == deque()
    assert manager.playback_state_pub.messages == [Bool(data=False)]
