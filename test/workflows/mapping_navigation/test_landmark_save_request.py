"""Landmark and waypoint saves share a bounded, cancellable authoring lane."""

from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from fault_detector_msgs.action import ExecuteNavigationSetup
from fault_detector_msgs.msg import NavigationSetupIntent, NavigationSetupState, TagElementArray
from std_msgs.msg import String

from fault_detector_spot.application.api.navigation_setup_api import NavigationSetupApi
from fault_detector_spot.navigation.landmark_observations import LandmarkObservationPending
from test_command_request_correlation import FakeClock
from workflows.mapping_navigation.test_navigation_setup_coordinator import coordinator, map_pose
from workflows.mapping_navigation.test_landmark_save_quality import (
    localization as state_localization,
    rig as state_rig,  # noqa: F401
    tag as state_tag,
)


@pytest.fixture
def rig(tmp_path):
    navigation, commands = coordinator(tmp_path)
    navigation.map_repository.create_empty("plant")
    navigation.observe_runtime("localization", "plant")
    context = navigation.open_context("navigation-ui").context
    now = [100.0]
    navigation._monotonic_clock = lambda: now[0]
    navigation.begin_landmark_capture = Mock(side_effect=lambda *_: object())
    navigation.finish_landmark_capture = Mock()
    navigation.visible_tag_pose = Mock(side_effect=LandmarkObservationPending("Waiting for localization"))
    navigation.begin_waypoint_capture = Mock(side_effect=lambda: object())
    navigation.finish_waypoint_capture = Mock()
    navigation.waypoint_capture_pose = Mock(side_effect=LandmarkObservationPending(
        "Waiting for localization acquired after Save was requested",
    ))
    apis = []
    yield SimpleNamespace(navigation=navigation, commands=commands, context=context, now=now, apis=apis)
    for api in apis:
        api.close()


@pytest.fixture(params=["landmark", "waypoint"])
def capture(rig, request):
    kind = request.param
    return SimpleNamespace(
        kind=kind, rig=rig,
        operation=(NavigationSetupIntent.OPERATION_ADD_VISIBLE_TAG_LANDMARK if kind == "landmark"
                   else NavigationSetupIntent.OPERATION_ADD_CURRENT_WAYPOINT),
        reader=(rig.navigation.visible_tag_pose if kind == "landmark"
                else rig.navigation.waypoint_capture_pose),
        finish=getattr(rig.navigation, f"finish_{kind}_capture"),
        begin=lambda context: getattr(rig.navigation, f"begin_{kind}_save")(
            context, "plant", 7 if kind == "landmark" else "motor_front"),
    )


def assert_nothing_saved(navigation):
    saved = navigation.map_repository.load("plant")
    assert not saved.localization_landmarks and not saved.waypoints


def api_rig(rig, *, operation=NavigationSetupIntent.OPERATION_ADD_VISIBLE_TAG_LANDMARK):
    callbacks = []
    node = Mock()
    node.get_clock.return_value = FakeClock()
    node.create_timer.side_effect = lambda _period, callback, **kwargs: callbacks.append(callback) or callback
    current = rig.navigation.current_snapshot(rig.context)
    with patch("fault_detector_spot.application.api.navigation_setup_api.ActionServer"):
        api = NavigationSetupApi(node, rig.navigation)
    rig.apis.append(api)
    rig.navigation.observe_runtime(current.mode, current.active_map)
    rig.context = rig.navigation.context(rig.context.context_id, rig.context.client_id)
    callbacks.clear()  # The remaining callback belongs to pose collection, not runtime monitoring.
    goal = ExecuteNavigationSetup.Goal(
        client_id=rig.context.client_id, context_id=rig.context.context_id,
        intent=NavigationSetupIntent(
            operation=operation,
            map_name="plant", tag_id=7, waypoint_name="motor_front",
        ),
    )
    handle = Mock(request=goal, is_cancel_requested=False)
    from rclpy.action import GoalResponse
    assert api._accept(goal) == GoalResponse.ACCEPT
    coroutine = api._execute(handle)
    waiting = coroutine.send(None)  # Waiting yields; no executor thread sleeps.
    assert waiting in api._pose_waiters
    assert not waiting.done()
    return api, handle, coroutine, callbacks[0]


def result(coroutine):
    with pytest.raises(StopIteration) as stopped:
        coroutine.send(None)
    return stopped.value.value


@pytest.mark.parametrize("mode", ["mapping", "localization"])
def test_pose_save_reports_progress_then_persists_without_motion(capture, mode):
    rig = capture.rig
    navigation = rig.navigation
    navigation.observe_runtime(mode, "plant")
    rig.context = navigation.context(rig.context.context_id, rig.context.client_id)
    api, handle, coroutine, poll = api_rig(rig, operation=capture.operation)
    feedback = handle.publish_feedback.call_args.args[0].state
    assert feedback.state == NavigationSetupState.STATE_RUNNING
    assert f"Collecting {capture.kind}" in feedback.detail
    assert str(capture.reader.side_effect) in feedback.detail
    assert_nothing_saved(navigation)
    handle.abort.assert_not_called()

    capture.reader.side_effect = None
    capture.reader.return_value = map_pose(4.0)
    poll()
    final = result(coroutine)
    assert final.state.state == NavigationSetupState.STATE_SUCCEEDED
    assert final.state.detail == f"{capture.kind.capitalize()} saved"
    assert final.state.request_id == feedback.request_id
    saved = navigation.map_repository.load("plant")
    if capture.kind == "landmark":
        assert len(saved.localization_landmarks) == 1 and not saved.waypoints
        assert saved.localization_landmarks[0].reference_tag.tag_id == 7
        assert saved.localization_landmarks[0].pose_map == map_pose(4.0)
    else:
        assert len(saved.waypoints) == 1 and not saved.localization_landmarks
        assert navigation.map_repository.get_waypoint("plant", "motor_front").pose_map == map_pose(4.0)
    capture.finish.assert_called_once()
    assert navigation._pose_save is None and not api._pose_waiters
    assert rig.commands.submitted == []
    handle.succeed.assert_called_once()
    api.node.destroy_timer.assert_called_once_with(poll)


def test_context_closed_during_progress_resolves_action_instead_of_escaping_timer(rig):
    api, handle, coroutine, poll = api_rig(rig)

    def close_before_progress(_request):
        rig.navigation.close_context(rig.context)
        raise LandmarkObservationPending("Waiting for a new observation")

    rig.navigation.poll_pose_save = close_before_progress
    poll()
    final = result(coroutine)
    assert final.state.state == NavigationSetupState.STATE_FAILED
    assert not api._pose_waiters
    assert rig.navigation._pose_save is None
    api.node.destroy_timer.assert_called_once_with(poll)


@pytest.mark.parametrize("interruption", ["cancel", "shutdown", "close", "timeout", "runtime_mode", "runtime_map"])
def test_interruption_never_saves_and_releases_capture(capture, interruption):
    rig = capture.rig
    api, handle, coroutine, poll = api_rig(rig, operation=capture.operation)
    feedback = handle.publish_feedback.call_args.args[0].state
    if interruption == "cancel":
        handle.is_cancel_requested = True
    elif interruption == "shutdown":
        api.request_shutdown()  # Resolve even when executor timers will no longer run.
    elif interruption == "close":
        rig.navigation.close_context(rig.context)
    elif interruption == "runtime_mode":
        rig.navigation.observe_runtime("none", "plant")
    elif interruption == "runtime_map":
        rig.navigation.observe_runtime("mapping", "other")
    else:
        rig.now[0] += 10.0  # Capture deadlines use monotonic time independently of ROS time.
    if interruption != "shutdown":
        poll()
    final = result(coroutine)
    expected = (NavigationSetupState.STATE_CANCELLED if interruption == "cancel"
                else NavigationSetupState.STATE_FAILED)
    assert final.state.state == expected
    assert final.state.request_id == feedback.request_id
    if interruption == "timeout":
        assert f"{capture.kind.capitalize()} not saved after 10 seconds" in final.state.detail
        assert str(capture.reader.side_effect) in final.state.detail
    if interruption == "runtime_mode":
        assert final.state.revision == rig.navigation.current_snapshot(rig.context).context.revision
        assert final.state.mode == NavigationSetupState.MODE_NONE
    assert_nothing_saved(rig.navigation)
    capture.finish.assert_called_once()
    assert rig.navigation._pose_save is None and not api._pose_waiters
    api.node.destroy_timer.assert_called_once_with(poll)


@pytest.mark.parametrize("detail", [
    "Localization estimate is stale: no new estimate for 1.80 s",
    "Current map-to-base_link transform is unavailable",
])
def test_terminal_capture_error_reaches_ui_without_writing(capture, detail):
    rig = capture.rig
    path = rig.navigation.map_repository.get_map_path("plant")
    before = path.read_text()
    api, handle, coroutine, poll = api_rig(rig, operation=capture.operation)
    capture.reader.side_effect = ValueError(detail)
    poll()
    final = result(coroutine)
    assert final.state.state == NavigationSetupState.STATE_FAILED
    assert final.state.detail == detail and final.state.context_id == rig.context.context_id
    assert path.read_text() == before and rig.commands.submitted == []
    handle.abort.assert_called_once_with()
    handle.succeed.assert_not_called()
    capture.finish.assert_called_once()
    assert rig.navigation._pose_save is None and not api._pose_waiters
    api.node.destroy_timer.assert_called_once_with(poll)


def test_capture_reserves_authoring_until_finish_or_close_and_ignores_late_finish(capture):
    rig = capture.rig
    navigation = rig.navigation
    request = capture.begin(rig.context)
    other = navigation.open_context("other-ui").context
    with pytest.raises(RuntimeError, match="active operation"):
        navigation.begin_landmark_save(other, "plant", 8)
    with pytest.raises(RuntimeError, match="active operation"):
        navigation.begin_waypoint_save(other, "plant", "other")
    with pytest.raises(RuntimeError, match="active operation"):
        navigation.add_current_waypoint(other, "plant", "waypoint")
    navigation.finish_pose_save(request)
    newer = capture.begin(rig.context)
    navigation.finish_pose_save(request)
    assert navigation._pose_save is newer
    capture.finish.assert_called_once_with(request.capture)
    navigation.close_context(rig.context)
    with pytest.raises(RuntimeError, match="closed or cancelled"):
        navigation.poll_pose_save(newer)
    assert capture.finish.call_count == 2
    capture.finish.assert_called_with(newer.capture)
    assert_nothing_saved(navigation)


@pytest.mark.parametrize("mode", ["mapping", "localization"])
def test_action_collects_new_state_observations_then_persists_landmark(rig, state_rig, mode):
    source = state_rig.source
    source.finish_landmark_capture(state_rig.capture_token)
    source._receive_active_map(String(data="plant"))
    before_click = state_rig.clock.now().nanoseconds / 1e9
    source._receive_localization_pose(state_localization(before_click))
    source._receive_visible_tags(TagElementArray(elements=[state_tag(before_click)]))
    state_rig.buffer.transform.assert_not_called()
    state_rig.advance(0.1)

    navigation = rig.navigation
    navigation.observe_runtime(mode, "plant")
    rig.context = navigation.context(rig.context.context_id, rig.context.client_id)
    navigation.begin_landmark_capture = source.begin_landmark_capture
    navigation.finish_landmark_capture = source.finish_landmark_capture
    navigation.visible_tag_pose = source.visible_tag_pose
    navigation._monotonic_clock = source._monotonic_clock
    api, handle, coroutine, poll = api_rig(rig)
    assert "localization acquired after Save" in handle.publish_feedback.call_args.args[0].state.detail

    # Delivery after the click does not make an earlier acquisition eligible.
    source._receive_localization_pose(state_localization(before_click))
    source._receive_visible_tags(TagElementArray(elements=[state_tag(before_click)]))
    poll()
    assert not navigation.map_repository.load("plant").localization_landmarks
    state_rig.buffer.transform.assert_not_called()
    handle.abort.assert_not_called()

    for sample in range(3):
        state_rig.advance(0.1)
        state_rig.observe()
        poll()
        if sample < 2:
            assert not navigation.map_repository.load("plant").localization_landmarks

    final = result(coroutine)
    assert final.state.state == NavigationSetupState.STATE_SUCCEEDED
    saved = navigation.map_repository.load("plant").localization_landmarks
    assert len(saved) == 1
    assert saved[0].reference_tag.tag_id == 7
    assert saved[0].pose_map.position.x == pytest.approx(11.0)
    assert saved[0].pose_map.position.z == pytest.approx(0.8)
    assert source._landmark_capture is None
    assert not source._landmark_windows
    assert not source._landmark_pending_observations
    assert not navigation._pose_save
    assert not api._pose_waiters
    assert rig.commands.submitted == []
    handle.succeed.assert_called_once()
    api.node.destroy_timer.assert_called_once_with(poll)
