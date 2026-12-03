"""Tests for navigation setup ownership and persistence."""

import pytest

from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.application.commanding.command_request import CommandOrigin, RecordingPolicy
from fault_detector_spot.application.commanding.semantic_command import SemanticCommand
from fault_detector_spot.application.controllers.command_controller import CommandControllerState
from fault_detector_spot.application.coordinators.navigation_setup_coordinator import (
    MODE_LOCALIZATION, MODE_MAPPING, MODE_NONE,
)
from navigation_setup_test_support import coordinator, map_pose


@pytest.fixture
def selected_navigation(tmp_path):
    navigation, boundary = coordinator(tmp_path)
    context = navigation.open_context("navigation-ui").context
    context = navigation.create_and_select_map(context, "plant").context
    return navigation, boundary, context


def test_pose_authoring_persists_unique_waypoint_and_visible_tag_without_robot_commands(selected_navigation):
    navigation, boundary, context = selected_navigation
    with pytest.raises(RuntimeError, match="Mapping or localization"):
        navigation.add_current_waypoint(context, "plant", "motor_front")
    navigation.observe_runtime(MODE_MAPPING, "plant")
    context = navigation.context(context.context_id, context.client_id)

    waypoint = navigation.add_current_waypoint(context, "plant", "motor_front")
    landmark = navigation.add_visible_tag_landmark(waypoint.context, "plant", 7)
    with pytest.raises(FileExistsError, match="Waypoint already exists"):
        navigation.add_current_waypoint(landmark.context, "plant", "motor_front")
    with pytest.raises(ValueError, match="No visible tag 8"):
        navigation.add_visible_tag_landmark(landmark.context, "plant", 8)

    definition = navigation.map_repository.load("plant")
    assert [item.waypoint_id for item in definition.waypoints] == ["motor_front"]
    assert [item.landmark_id for item in definition.localization_landmarks] == ["Tag_7"]
    assert landmark.waypoint_names == ("motor_front",)
    assert boundary.submitted == []


def test_runtime_operation_uses_semantic_nonrecordable_command(selected_navigation):
    navigation, boundary, context = selected_navigation
    statuses = []
    navigation.add_status_listener(statuses.append)

    operation = navigation.submit_runtime_operation(context, 5, CommandID.START_SLAM, "plant")

    assert boundary.submitted == [operation.request]
    assert operation.request.origin is CommandOrigin.NAVIGATION_SETUP
    assert operation.request.recording_policy is RecordingPolicy.EXCLUDE
    assert isinstance(operation.request.command, SemanticCommand)
    assert operation.request.command.command_id is CommandID.START_SLAM
    assert operation.request.command.map_name == "plant"
    navigation.observe_runtime(MODE_MAPPING, "plant")
    boundary.emit(operation.request, CommandControllerState.SUCCEEDED, "Mapping started")
    assert statuses[-1].snapshot.mode == MODE_MAPPING
    assert statuses[-1].detail == "Mapping started"


@pytest.mark.parametrize("mode", [MODE_NONE, MODE_LOCALIZATION, MODE_MAPPING])
@pytest.mark.parametrize("saved_database", [False, True])
def test_mapping_admission_requires_localization_for_saved_maps(
    selected_navigation, tmp_path, mode, saved_database,
):
    navigation, boundary, context = selected_navigation
    if saved_database:
        (tmp_path / "plant.db").write_bytes(b"saved map")
    navigation.observe_runtime(mode, "plant")
    context = navigation.context(context.context_id, context.client_id)

    if saved_database and mode == MODE_NONE:
        with pytest.raises(RuntimeError, match="start localization for this map"):
            navigation.submit_runtime_operation(context, 5, CommandID.START_SLAM, "plant")
        assert boundary.submitted == []
        assert navigation.snapshot(context).mode == MODE_NONE
        assert (tmp_path / "plant.db").read_bytes() == b"saved map"
        # Rejection must not reserve the operation lane needed to localize.
        operation = navigation.submit_runtime_operation(context, 6, CommandID.START_LOCALIZATION, "plant")
    else:
        operation = navigation.submit_runtime_operation(context, 5, CommandID.START_SLAM, "plant")
    assert boundary.submitted == [operation.request]


def test_delete_map_requires_deselection_and_removes_definition_and_database(selected_navigation, tmp_path):
    navigation, _, context = selected_navigation
    (tmp_path / "plant.db").write_bytes(b"database")
    with pytest.raises(ValueError, match="active map"):
        navigation.delete_map(context, "plant")
    assert (tmp_path / "plant.db").read_bytes() == b"database"
    context = navigation.create_and_select_map(context, "other").context

    state = navigation.delete_map(context, "plant")

    assert state.map_names == ("other",)
    assert state.active_map == "other"
    assert not (tmp_path / "plant.json").exists()
    assert not (tmp_path / "plant.db").exists()


def test_context_allows_only_one_runtime_operation(selected_navigation):
    navigation, boundary, context = selected_navigation
    operation = navigation.submit_runtime_operation(context, 5, CommandID.START_SLAM, "plant")
    with pytest.raises(RuntimeError, match="active operation"):
        navigation.submit_runtime_operation(context, 6, CommandID.START_LOCALIZATION, "plant")
    assert boundary.submitted == [operation.request]


@pytest.mark.parametrize("synchronous", [False, True], ids=["delayed-cancel", "synchronous-cancel"])
def test_close_cancels_operation_and_releases_context_only_when_cancelled(selected_navigation, synchronous):
    navigation, boundary, context = selected_navigation
    operation = navigation.submit_runtime_operation(context, 5, CommandID.START_SLAM, "plant")
    if synchronous:
        def cancel(request_id):
            boundary.cancelled.append(request_id)
            boundary.emit(operation.request, CommandControllerState.CANCELLED)
            return request_id
        boundary.cancel = cancel

    navigation.close_context(context)

    assert boundary.cancelled == [operation.request_id]
    if not synchronous:
        assert navigation.setup_coordinator.contexts == (context,)
        boundary.emit(operation.request, CommandControllerState.CANCELLED)
    assert navigation.setup_coordinator.contexts == ()


def test_client_cannot_use_another_clients_context(selected_navigation):
    navigation, _, context = selected_navigation
    with pytest.raises(ValueError, match="does not own"):
        navigation.context(context.context_id, "other-ui")


def pending_swap(tmp_path):
    navigation, boundary = coordinator(tmp_path)
    owner = navigation.open_context("owner").context
    owner = navigation.create_and_select_map(owner, "plant").context
    owner = navigation.create_map_definition(owner, "other").context
    other = navigation.open_context("other-client").context
    operation = navigation.submit_runtime_operation(
        owner, operation_code=1, command_id=CommandID.SWAP_MAP,
        map_name="other",
    )
    return navigation, boundary, owner, other, operation


@pytest.mark.parametrize("action", ["select", "delete", "create_select", "runtime"])
def test_pending_runtime_blocks_other_contexts(tmp_path, action):
    navigation, boundary, owner, other, operation = pending_swap(tmp_path)
    actions = {
        "select": lambda: navigation.select_map(other, "other"),
        "delete": lambda: navigation.delete_map(other, "other"),
        "create_select": lambda: navigation.create_and_select_map(other, "new"),
        "runtime": lambda: navigation.submit_runtime_operation(
            other, 2, CommandID.START_SLAM, "plant",
        ),
    }
    with pytest.raises(RuntimeError, match="active operation"):
        actions[action]()
    assert navigation.snapshot(other).active_map == "plant"
    assert navigation.map_repository.exists("other")
    assert not navigation.map_repository.exists("new")
    assert boundary.submitted == [operation.request]


@pytest.mark.parametrize("state", [
    CommandControllerState.SUCCEEDED,
    CommandControllerState.FAILED,
    CommandControllerState.CANCELLED,
])
def test_shared_runtime_released_only_at_terminal_status(tmp_path, state):
    navigation, boundary, owner, other, operation = pending_swap(tmp_path)
    navigation.cancel(owner, operation.request_id)
    with pytest.raises(RuntimeError, match="active operation"):
        navigation.select_map(other, "plant")
    boundary.emit(operation.request, state)
    result = navigation.select_map(other, "plant")
    assert result.active_map == "plant"


def test_closing_owner_keeps_shared_runtime_reserved_until_cancel_finishes(tmp_path):
    navigation, boundary, owner, other, operation = pending_swap(tmp_path)
    navigation.close_context(owner)
    with pytest.raises(RuntimeError, match="active operation"):
        navigation.delete_map(other, "other")
    boundary.emit(operation.request, CommandControllerState.CANCELLED)
    with pytest.raises(LookupError):
        navigation.context(owner.context_id, owner.client_id)
    result = navigation.delete_map(other, "other")
    assert result.map_names == ("plant",)


def test_dispatch_failure_releases_shared_runtime(tmp_path, monkeypatch):
    navigation, boundary = coordinator(tmp_path)
    owner = navigation.open_context("owner").context
    owner = navigation.create_and_select_map(owner, "plant").context
    other = navigation.open_context("other").context

    def fail_submit(_request):
        raise RuntimeError("dispatch failed")

    monkeypatch.setattr(boundary, "submit", fail_submit)
    with pytest.raises(RuntimeError, match="dispatch failed"):
        navigation.submit_runtime_operation(owner, 1, CommandID.START_SLAM, "plant")
    assert navigation.select_map(other, "plant").active_map == "plant"


def test_concurrent_request_cannot_enter_between_validation_and_registration(tmp_path, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    navigation, boundary = coordinator(tmp_path)
    owner = navigation.open_context("owner").context
    owner = navigation.create_and_select_map(owner, "plant").context
    other = navigation.open_context("other").context
    entered = Event()
    release = Event()
    original = navigation.command_factory.create

    def create(*args, **kwargs):
        entered.set()
        assert release.wait(5)
        return original(*args, **kwargs)

    monkeypatch.setattr(navigation.command_factory, "create", create)
    with ThreadPoolExecutor(max_workers=2) as pool:
        first = pool.submit(navigation.submit_runtime_operation,
                            owner, 1, CommandID.START_SLAM, "plant")
        assert entered.wait(5)
        second = pool.submit(navigation.select_map, other, "plant")
        release.set()
        operation = first.result(timeout=5)
        with pytest.raises(RuntimeError, match="active operation"):
            second.result(timeout=5)
    assert boundary.submitted == [operation.request]


def test_close_before_dispatch_cancels_prepared_request_without_motion(tmp_path, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    navigation, boundary = coordinator(tmp_path)
    owner = navigation.open_context("owner").context
    owner = navigation.create_and_select_map(owner, "plant").context
    other = navigation.open_context("other").context
    entered = Event()
    release = Event()
    original = navigation.setup_coordinator.submit

    def submit(operation):
        entered.set()
        assert release.wait(5)
        return original(operation)

    monkeypatch.setattr(navigation.setup_coordinator, "submit", submit)
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(navigation.submit_runtime_operation,
                              owner, 1, CommandID.START_SLAM, "plant")
        assert entered.wait(5)
        try:
            navigation.close_context(owner)
            assert navigation.select_map(other, "plant").active_map == "plant"
        finally:
            release.set()
        with pytest.raises(ValueError, match="not prepared"):
            pending.result(timeout=5)
    assert boundary.cancelled == []
    assert boundary.submitted == []


def test_coordinator_shutdown_retains_context_until_terminal_result(tmp_path):
    navigation, boundary, owner, other, operation = pending_swap(tmp_path)
    navigation.close()
    navigation.close()
    assert boundary.cancelled == []
    assert navigation.setup_coordinator.contexts == (owner,)
    boundary.emit(operation.request, CommandControllerState.STOP_UNCONFIRMED)
    assert navigation.setup_coordinator.contexts == (owner,)
    boundary.emit(operation.request, CommandControllerState.CANCELLED)
    assert navigation.setup_coordinator.contexts == ()


def test_runtime_observation_is_authoritative_over_command_success(tmp_path):
    navigation, boundary = coordinator(tmp_path)
    owner = navigation.open_context("owner").context
    owner = navigation.create_and_select_map(owner, "plant").context
    statuses = []
    navigation.add_status_listener(statuses.append)
    operation = navigation.submit_runtime_operation(owner, 1, CommandID.START_SLAM, "plant")
    navigation.observe_runtime("none", "plant", "RTAB-Map process exited unexpectedly")
    boundary.emit(operation.request, CommandControllerState.SUCCEEDED)
    assert statuses[-1].snapshot.mode == "none"
    assert "exited" in statuses[-1].snapshot.runtime_error
    navigation.observe_runtime("localization", "plant", "Nav2 is not running")
    assert statuses[-1].state is CommandControllerState.FAILED
    assert statuses[-1].snapshot.mode == "localization"
    current = statuses[-1].snapshot.context
    navigation.observe_runtime(None, "", "Runtime status unavailable")
    current = statuses[-1].snapshot.context
    assert statuses[-1].snapshot.mode == "localization"
    with pytest.raises(RuntimeError, match="unavailable"):
        navigation.select_map(current, "plant")
    navigation.observe_runtime("none", "plant")
    assert navigation.select_map(statuses[-1].snapshot.context, "plant").mode == "none"


def test_stopped_runtime_heartbeat_does_not_replace_selected_map(tmp_path):
    navigation, _ = coordinator(tmp_path)
    context = navigation.open_context("owner").context
    context = navigation.create_and_select_map(context, "plant").context
    context = navigation.create_and_select_map(context, "other").context
    navigation.observe_runtime("none", "plant")
    current = navigation.context(context.context_id, context.client_id)
    assert navigation.snapshot(current).active_map == "other"
