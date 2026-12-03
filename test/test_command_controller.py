"""Tests for transport-independent semantic command execution."""

import pytest

from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.application.commanding.command_request import (
    CommandOrigin,
    CommandRequest,
    RecordingPolicy,
)
from fault_detector_spot.application.commanding.semantic_command import (
    SemanticCommand,
)
from fault_detector_spot.application.controllers.command_controller import (
    CommandController,
    CommandControllerState,
    CommandExecutionStatus,
    CommandExecutionUnresolved,
    DuplicateCommandRequest,
)


def make_request(command_id, client_id="operator_ui"):
    return CommandRequest.create(
        command=SemanticCommand(command_id=command_id),
        client_id=client_id,
        origin=CommandOrigin.OPERATIONAL,
        recording_policy=(
            RecordingPolicy.INCLUDE_IF_RECORDING_ACTIVE
        ),
    )


def execution_status(request_id, state, buffered_count=0, detail="", *,
                     sequence=1, instance_id="test-execution-owner"):
    return CommandExecutionStatus(
        request_id=request_id,
        state=state,
        detail=detail,
        buffered_command_count=buffered_count,
        execution_instance_id=instance_id,
        status_sequence=sequence,
        execution_idle=state in {CommandControllerState.SUCCEEDED, CommandControllerState.FAILED,
                                 CommandControllerState.CANCELLED, CommandControllerState.STOP_CONFIRMED},
    )


def test_semantic_queue_is_fifo_and_internal_success_cannot_release_ownership():
    dispatched, accepted, states = [], [], []
    controller = CommandController(dispatched.append)
    controller.add_accepted_listener(accepted.append)
    controller.add_status_listener(states.append)
    first = make_request(CommandID.MOVE_ARM_TO_TAG_AND_WAIT)
    second, third = make_request(CommandID.READY_ARM), make_request(CommandID.STOW_ARM)
    for request in (first, second, third):
        controller.submit(request)

    assert accepted == [first, second, third]
    assert states[1].state is CommandControllerState.DISPATCHED
    assert states[1].detail.startswith(f"Dispatched {first.command.command_id.value} to behavior tree")
    assert dispatched == [first]
    assert controller.active_request_id == first.request_id
    assert controller.queued_request_ids == (second.request_id, third.request_id)
    assert isinstance(controller._active.command, SemanticCommand)
    assert states[-1].request_id == third.request_id
    assert states[-1].state is CommandControllerState.QUEUED
    assert states[-1].buffered_command_count == 2

    for sequence, state, buffered in (
        (1, CommandControllerState.RUNNING, 2),
        (2, CommandControllerState.SUCCEEDED, 1),
    ):
        assert controller.handle_execution_status(execution_status(
            first.request_id, state, buffered_count=buffered, sequence=sequence,
        ))
        assert dispatched == [first]
        assert controller.active_request_id == first.request_id
        assert controller.queued_request_ids == (second.request_id, third.request_id)

    controller.handle_execution_status(execution_status(
        first.request_id, CommandControllerState.SUCCEEDED, sequence=3,
    ))
    assert dispatched == [first, second]
    assert controller.active_request_id == second.request_id
    assert controller.queued_request_ids == (third.request_id,)
    assert states[-2].request_id == first.request_id
    assert states[-2].state is CommandControllerState.SUCCEEDED
    assert states[-2].buffered_command_count == 2
    assert states[-1].request_id == second.request_id
    assert states[-1].state is CommandControllerState.DISPATCHED
    assert states[-1].buffered_command_count == 1

    controller.handle_execution_status(execution_status(
        second.request_id, CommandControllerState.SUCCEEDED, sequence=4,
    ))
    assert dispatched == [first, second, third]
    assert controller.active_request_id == third.request_id
    assert controller.queued_request_ids == ()


def test_duplicate_request_identity_is_rejected():
    controller = CommandController(dispatch_request=lambda _request: None)
    request = make_request(CommandID.STAND_UP)
    controller.submit(request)

    with pytest.raises(DuplicateCommandRequest):
        controller.submit(request)


def test_emergency_stop_clears_queue_and_bypasses_active_request():
    dispatched = []
    states = []
    controller = CommandController(dispatch_request=dispatched.append)
    controller.add_status_listener(states.append)
    first = make_request(CommandID.MOVE_TO_WAYPOINT)
    second = make_request(CommandID.STOW_ARM)
    controller.submit(first)
    controller.submit(second)

    emergency_request_id = controller.cancel_all()
    controller.poll()

    assert [request.request_id for request in dispatched] == [
        first.request_id,
        emergency_request_id,
    ]
    assert controller.active_request_id == first.request_id
    assert controller.queued_request_ids == ()
    cancelled = {
        status.request_id
        for status in states
        if status.state is CommandControllerState.CANCELLED
    }
    assert cancelled == {second.request_id}
    assert states[-2].state is CommandControllerState.STOP_REQUESTED
    assert dispatched[-1].stop_request_ids == (first.request_id,)
    assert dispatched[-1].command.command_id is CommandID.EMERGENCY_CANCEL


def test_controller_rejects_non_semantic_payload():
    request = CommandRequest.create(
        command=object(),
        client_id="operator-ui",
        origin=CommandOrigin.OPERATIONAL,
        recording_policy=RecordingPolicy.EXCLUDE,
    )
    controller = CommandController(dispatch_request=lambda _request: None)

    with pytest.raises(TypeError, match="SemanticCommand"):
        controller.submit(request)


@pytest.mark.parametrize("query_owner", [False, True])
def test_lost_ack_retains_lane_and_accepts_late_feedback_without_resending(query_owner):
    now = [0.0]
    dispatched, queried, states = [], [], []
    controller = CommandController(dispatched.append, monotonic_clock=lambda: now[0])
    if query_owner:
        controller.configure_reconciliation(queried.append)
    controller.add_status_listener(states.append)
    first, second = make_request(CommandID.READY_ARM), make_request(CommandID.STOW_ARM)
    controller.submit(first)
    controller.submit(second)
    for instant in (3.1, 3.2, 6.2):
        now[0] = instant
        controller.poll()
    latest = next(status for status in reversed(states) if status.request_id == first.request_id)
    assert latest.state is CommandControllerState.UNKNOWN
    assert "did not acknowledge" in latest.detail
    assert queried == ([first.request_id, first.request_id] if query_owner else [])
    assert dispatched == [first]
    assert controller.active_request_id == first.request_id
    assert controller.queued_request_ids == (second.request_id,)
    with pytest.raises(RuntimeError):
        controller.run_if_idle(lambda: pytest.fail("Unresolved lane admitted setup mutation"))
    assert controller.handle_execution_status(execution_status(first.request_id, CommandControllerState.RUNNING))
    assert controller.active_request_id == first.request_id
    assert controller.handle_execution_status(execution_status(first.request_id, CommandControllerState.SUCCEEDED, sequence=2))
    assert dispatched == [first, second]
    assert not controller.handle_execution_status(execution_status(first.request_id, CommandControllerState.RUNNING))


@pytest.mark.parametrize("state", [CommandControllerState.SUCCEEDED, CommandControllerState.FAILED,
                                  CommandControllerState.CANCELLED, CommandControllerState.STOP_CONFIRMED])
def test_terminal_without_nonexecuting_proof_retains_lane_and_disables_continuation(state):
    dispatched, states = [], []
    controller = CommandController(dispatched.append)
    controller.add_status_listener(states.append)
    first, second = make_request(CommandID.READY_ARM), make_request(CommandID.STOW_ARM)
    controller.submit(first)
    controller.submit(second)
    assert controller.handle_execution_status(CommandExecutionStatus(
        first.request_id, state, retry_safe=True, continuation_safe=True,
        execution_instance_id="test-execution-owner", status_sequence=1,
    ))
    assert controller.active_request_id == first.request_id
    assert dispatched == [first]
    assert states[-1].state is CommandControllerState.UNKNOWN
    assert not states[-1].retry_safe and not states[-1].continuation_safe
    assert states[-1].execution_idle is False


def test_submission_exception_after_possible_delivery_does_not_advance_or_resend():
    dispatched, states = [], []
    def send(request):
        dispatched.append(request)
        raise RuntimeError("publish outcome unavailable")
    controller = CommandController(send)
    controller.add_status_listener(states.append)
    first, second = make_request(CommandID.READY_ARM), make_request(CommandID.STOW_ARM)
    controller.submit(first)
    with pytest.raises(CommandExecutionUnresolved):
        controller.submit(second)
    controller.poll()
    assert dispatched == [first]
    assert controller.active_request_id == first.request_id
    assert any(status.state is CommandControllerState.UNKNOWN for status in states)
    controller.configure_dispatch(dispatched.append)
    assert dispatched == [first]
    controller.handle_execution_status(execution_status(first.request_id, CommandControllerState.SUCCEEDED))
    controller.submit(second)
    assert dispatched == [first, second]


def test_running_request_queries_for_lost_terminal_feedback():
    now, queried = [0.0], []
    controller = CommandController(lambda _: None, monotonic_clock=lambda: now[0])
    controller.configure_reconciliation(queried.append)
    request = make_request(CommandID.STAND_UP)
    controller.submit(request)
    controller.handle_execution_status(execution_status(request.request_id, CommandControllerState.RUNNING))
    now[0] = 4.0
    controller.poll()
    assert queried == [request.request_id]
    controller.handle_execution_status(execution_status(request.request_id, CommandControllerState.UNKNOWN, sequence=2))
    assert controller.active_request_id == request.request_id


def test_synchronous_ack_is_not_overwritten_by_dispatched_notification():
    states = []
    controller = CommandController()
    controller.configure_dispatch(lambda request: controller.handle_execution_status(
        execution_status(request.request_id, CommandControllerState.RUNNING)))
    controller.add_status_listener(states.append)
    controller.submit(make_request(CommandID.STAND_UP))
    assert [status.state for status in states] == [CommandControllerState.QUEUED, CommandControllerState.RUNNING]


@pytest.mark.parametrize("original_first", [True, False])
def test_stop_requires_both_original_and_stop_owner_confirmation(original_first):
    dispatched, states = [], []
    controller = CommandController(dispatched.append)
    controller.add_status_listener(states.append)
    first = make_request(CommandID.READY_ARM)
    controller.submit(first)
    stop_id = controller.cancel_all()
    controller.poll()
    second = make_request(CommandID.STOW_ARM)
    with pytest.raises(CommandExecutionUnresolved, match="latched"):
        controller.submit(second)
    # A start result or cancellation acceptance is not physical stop proof.
    controller.handle_execution_status(execution_status(first.request_id, CommandControllerState.SUCCEEDED))
    controller.handle_execution_status(execution_status(stop_id, CommandControllerState.SUCCEEDED))
    assert len(dispatched) == 2
    assert controller.active_request_id == first.request_id
    ids = [first.request_id, stop_id] if original_first else [stop_id, first.request_id]
    controller.handle_execution_status(execution_status(ids[0], CommandControllerState.STOP_CONFIRMED, sequence=2))
    assert len(dispatched) == 2
    controller.handle_execution_status(execution_status(ids[1], CommandControllerState.STOP_CONFIRMED, sequence=2))
    assert len(dispatched) == 2
    assert controller.software_stop_status.stop_confirmed
    assert controller.software_stop_status.latched
    with pytest.raises(CommandExecutionUnresolved, match="latched"):
        controller.submit(second)
    assert all(status.execution_idle for status in states if status.state is CommandControllerState.STOP_CONFIRMED)


def test_failed_stop_and_repeated_cancel_keep_original_identity_without_resending():
    now, dispatched = [0.0], []
    controller = CommandController(dispatched.append, monotonic_clock=lambda: now[0])
    original = make_request(CommandID.READY_ARM)
    controller.submit(original)
    stop_id = controller.cancel_all()
    controller.poll()
    controller.handle_execution_status(execution_status(stop_id, CommandControllerState.FAILED))
    now[0] = 4.0
    controller.poll()
    assert controller.active_request_id == original.request_id
    retry_id = controller.cancel_all()
    controller.poll()
    assert retry_id == stop_id
    assert len(dispatched) == 2
    assert dispatched[-1].stop_request_ids == (original.request_id,)
    for request_id in (original.request_id, stop_id):
        controller.handle_execution_status(execution_status(request_id, CommandControllerState.STOP_CONFIRMED, sequence=2))
    assert controller.active_request_id == ""


def test_stop_confirmation_before_bookkeeping_is_buffered_and_reconciled():
    controller = CommandController()
    def dispatch(request):
        if request.command.command_id is CommandID.EMERGENCY_CANCEL:
            controller.handle_execution_status(execution_status(request.request_id, CommandControllerState.STOP_CONFIRMED))
    controller.configure_dispatch(dispatch)
    stop_id = controller.cancel_all()
    controller.poll()
    assert controller.active_request_id == ""
    assert controller.knows_request(stop_id)


def test_healthy_owner_heartbeats_allow_a_long_running_command_without_replay():
    now, dispatched, states = [0.0], [], []
    controller = CommandController(dispatched.append, monotonic_clock=lambda: now[0],
                                   heartbeat_timeout_sec=5.0)
    controller.add_status_listener(states.append)
    request = make_request(CommandID.WAIT_TIME)
    queued = make_request(CommandID.STAND_UP)
    controller.submit(request)
    controller.submit(queued)
    for sequence in range(1, 21):
        now[0] = float(sequence * 2)
        assert controller.handle_execution_status(execution_status(
            request.request_id, CommandControllerState.RUNNING, sequence=sequence,
            detail="Waiting for the requested interval",
        ))
        controller.poll()
        assert next(status for status in reversed(states) if status.request_id == request.request_id).state is CommandControllerState.RUNNING
        assert controller.active_request_id == request.request_id
        assert controller.queued_request_ids == (queued.request_id,)
    assert dispatched == [request]
    assert not any(status.state is CommandControllerState.UNKNOWN for status in states)


def test_missing_heartbeat_blocks_new_admission_but_same_owner_can_reconcile():
    now, dispatched, queried, states = [0.0], [], [], []
    controller = CommandController(dispatched.append, monotonic_clock=lambda: now[0],
                                   heartbeat_timeout_sec=5.0)
    controller.configure_reconciliation(queried.append)
    controller.add_status_listener(states.append)
    request, queued = make_request(CommandID.READY_ARM), make_request(CommandID.STAND_UP)
    controller.submit(request)
    controller.submit(queued)
    controller.handle_execution_status(execution_status(request.request_id, CommandControllerState.RUNNING))
    now[0] = 5.1
    controller.poll()

    latest = next(status for status in reversed(states) if status.request_id == request.request_id)
    assert latest.state is CommandControllerState.UNKNOWN
    assert "liveness" in latest.detail
    assert queried == [request.request_id]
    rejected = make_request(CommandID.STOW_ARM)
    with pytest.raises(CommandExecutionUnresolved):
        controller.submit(rejected)
    assert not controller.knows_request(rejected.request_id)
    assert controller.queued_request_ids == (queued.request_id,)
    assert dispatched == [request]

    # A new observation from the same process restores liveness without resending.
    assert controller.handle_execution_status(execution_status(
        request.request_id, CommandControllerState.RUNNING, sequence=2,
    ))
    assert next(status for status in reversed(states) if status.request_id == request.request_id).state is CommandControllerState.RUNNING
    controller.poll()
    assert dispatched == [request]
    assert controller.handle_execution_status(execution_status(
        request.request_id, CommandControllerState.SUCCEEDED, sequence=3,
    ))
    assert dispatched == [request, queued]
    assert not controller.handle_execution_status(execution_status(
        request.request_id, CommandControllerState.SUCCEEDED, sequence=4,
    ))


@pytest.mark.parametrize("sequence", [0, 1])
def test_cached_or_invalid_owner_observation_does_not_renew_liveness(sequence):
    now, states = [0.0], []
    controller = CommandController(lambda request: None, monotonic_clock=lambda: now[0])
    controller.add_status_listener(states.append)
    request = make_request(CommandID.READY_ARM)
    controller.submit(request)
    controller.handle_execution_status(execution_status(request.request_id, CommandControllerState.RUNNING))
    now[0] = 4.9
    assert not controller.handle_execution_status(execution_status(
        request.request_id, CommandControllerState.RUNNING, sequence=sequence,
    ))
    now[0] = 5.1
    controller.poll()
    assert states[-1].state is CommandControllerState.UNKNOWN
    assert controller.active_request_id == request.request_id


def test_processing_delay_does_not_turn_old_receipt_into_a_live_heartbeat():
    now, states = [0.0], []
    controller = CommandController(lambda request: None, monotonic_clock=lambda: now[0])
    controller.add_status_listener(states.append)
    request = make_request(CommandID.READY_ARM)
    controller.submit(request)
    controller.handle_execution_status(execution_status(request.request_id, CommandControllerState.RUNNING))
    now[0] = 10.0
    assert controller.handle_execution_status(execution_status(
        request.request_id, CommandControllerState.RUNNING, sequence=2,
    ), receipt_monotonic=1.0)
    assert states[-1].state is CommandControllerState.UNKNOWN
    with pytest.raises(CommandExecutionUnresolved):
        controller.submit(make_request(CommandID.STOW_ARM))
    assert controller.active_request_id == request.request_id


@pytest.mark.parametrize("instance_id,sequence", [("", 1), ("owner", 0), ("owner", -1),
                                                  ("owner", True)])
def test_feedback_without_valid_owner_evidence_cannot_acknowledge_or_release(instance_id, sequence):
    now, states = [0.0], []
    controller = CommandController(lambda request: None, monotonic_clock=lambda: now[0])
    controller.add_status_listener(states.append)
    request = make_request(CommandID.READY_ARM)
    controller.submit(request)
    assert not controller.handle_execution_status(execution_status(
        request.request_id, CommandControllerState.SUCCEEDED,
        instance_id=instance_id, sequence=sequence,
    ))
    now[0] = 3.1
    controller.poll()
    assert states[-1].state is CommandControllerState.UNKNOWN
    assert controller.active_request_id == request.request_id


def test_restarted_owner_and_delayed_old_process_cannot_release_unresolved_motion():
    dispatched, states = [], []
    controller = CommandController(dispatched.append)
    controller.add_status_listener(states.append)
    request, queued = make_request(CommandID.READY_ARM), make_request(CommandID.STAND_UP)
    controller.submit(request)
    controller.submit(queued)
    controller.bind_execution_owner(request.request_id, "old-process")
    controller.handle_execution_status(execution_status(
        request.request_id, CommandControllerState.RUNNING, instance_id="old-process",
    ))
    controller.execution_owner_changed("old-process", "new-process")
    assert states[-1].state is CommandControllerState.UNKNOWN
    for instance_id in ("new-process", "old-process"):
        assert not controller.handle_execution_status(execution_status(
            request.request_id, CommandControllerState.SUCCEEDED,
            instance_id=instance_id, sequence=100,
        ))
    with pytest.raises(ValueError):
        controller.bind_execution_owner(request.request_id, "new-process")
    with pytest.raises(CommandExecutionUnresolved):
        controller.submit(make_request(CommandID.STOW_ARM))
    assert controller.active_request_id == request.request_id
    assert controller.queued_request_ids == (queued.request_id,)
    assert dispatched == [request]


def test_repeated_cancel_is_idempotent_before_ack_during_stop_and_after_timeout():
    now, dispatched, states = [0.0], [], []
    controller = CommandController(dispatched.append, monotonic_clock=lambda: now[0])
    controller.add_status_listener(states.append)
    request = make_request(CommandID.READY_ARM)
    controller.submit(request)
    controller.handle_execution_status(execution_status(request.request_id, CommandControllerState.RUNNING))
    stop_id = controller.cancel_all()
    assert controller.cancel_all() == stop_id
    controller.poll()
    assert controller.cancel_all() == stop_id
    controller.handle_execution_status(execution_status(
        stop_id, CommandControllerState.STOP_REQUESTED,
    ))
    controller.handle_execution_status(execution_status(
        request.request_id, CommandControllerState.STOP_REQUESTED, sequence=2,
    ))
    now[0] = 6.0
    controller.poll()
    assert controller.cancel_all() == stop_id
    controller.poll()
    assert len(dispatched) == 2
    assert controller.active_request_id == request.request_id
    assert any(status.request_id == stop_id and status.state is CommandControllerState.STOP_UNCONFIRMED
               for status in states)
    controller.handle_execution_status(execution_status(
        request.request_id, CommandControllerState.STOP_CONFIRMED, sequence=3,
    ))
    controller.handle_execution_status(execution_status(
        stop_id, CommandControllerState.STOP_CONFIRMED, sequence=2,
    ))
    assert not controller.active_request_id
    assert controller.cancel_all() == stop_id
    assert len(dispatched) == 2
    assert controller.software_stop_status.latched


def test_reconciliation_timeout_fails_queue_and_waits_for_real_stop_before_release():
    from dataclasses import replace

    now, dispatched, states = [0.0], [], []
    controller = CommandController(
        dispatch_request=dispatched.append, monotonic_clock=lambda: now[0],
        reconciliation_timeout_sec=10.0,
    )
    controller.add_status_listener(states.append)
    active = make_request(CommandID.READY_ARM)
    queued = make_request(CommandID.MOVE_SAFE_APPROACH)
    controller.submit(active)
    controller.submit(queued)
    now[0] = 3.0
    controller.poll()
    now[0] = 12.9
    controller.poll()
    assert dispatched == [active]
    now[0] = 13.0
    controller.poll()
    stop = dispatched[-1]
    assert stop.command.command_id is CommandID.EMERGENCY_CANCEL
    assert stop.stop_request_ids == (active.request_id,)
    queued_status = next(s for s in reversed(states) if s.request_id == queued.request_id)
    assert queued_status.state is CommandControllerState.FAILED
    assert "timed out before dispatch" in queued_status.detail
    assert controller.queued_request_ids == ()
    assert controller.active_request_id == active.request_id
    now[0] = 100.0
    controller.poll()
    assert len(dispatched) == 2
    assert controller.active_request_id == active.request_id
    # A late success or a stop lacking idle proof cannot free the lane.
    controller.handle_execution_status(execution_status(active.request_id, CommandControllerState.SUCCEEDED))
    controller.handle_execution_status(replace(execution_status(
        active.request_id, CommandControllerState.STOP_CONFIRMED, sequence=2), execution_idle=False))
    assert controller.active_request_id == active.request_id
    controller.handle_execution_status(execution_status(
        active.request_id, CommandControllerState.STOP_CONFIRMED, sequence=3))
    result = next(s for s in reversed(states) if s.request_id == active.request_id)
    assert result.state is CommandControllerState.FAILED
    assert result.execution_idle and "timed out" in result.detail
    controller.handle_execution_status(execution_status(stop.request_id, CommandControllerState.STOP_CONFIRMED))
    assert controller.active_request_id == ""
    assert controller.software_stop_status.stop_confirmed
    assert controller.software_stop_status.latched
    assert not controller.handle_execution_status(execution_status(
        active.request_id, CommandControllerState.SUCCEEDED, sequence=4))


def test_reconciliation_deadline_survives_unknown_updates_but_resets_on_live_execution():
    now, dispatched = [0.0], []
    controller = CommandController(
        dispatch_request=dispatched.append, monotonic_clock=lambda: now[0],
        reconciliation_timeout_sec=10.0,
    )
    active = make_request(CommandID.READY_ARM)
    controller.submit(active)
    now[0] = 3.0
    controller.poll()
    now[0] = 8.0
    controller.handle_execution_status(execution_status(active.request_id, CommandControllerState.UNKNOWN))
    now[0] = 12.0
    controller.handle_execution_status(execution_status(
        active.request_id, CommandControllerState.RUNNING, sequence=2))
    now[0] = 13.0
    controller.poll()
    assert dispatched == [active]
    now[0] = 17.0
    controller.poll()
    now[0] = 26.0
    controller.handle_execution_status(execution_status(
        active.request_id, CommandControllerState.UNKNOWN, sequence=3))
    controller.poll()
    assert dispatched == [active]
    now[0] = 27.0
    controller.poll()
    assert dispatched[-1].command.command_id is CommandID.EMERGENCY_CANCEL
