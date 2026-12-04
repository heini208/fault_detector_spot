"""Waypoint Save shares the bounded, cancellable navigation capture workflow."""

import pytest
from fault_detector_msgs.msg import NavigationSetupIntent, NavigationSetupState
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from std_msgs.msg import String

from workflows.mapping_navigation.test_landmark_save_request import api_rig, result, rig  # noqa: F401
from workflows.mapping_navigation.test_landmark_save_quality import localization, rig as state_rig  # noqa: F401


def test_duplicate_waypoint_rejected_before_starting_capture(rig):
    navigation = rig.navigation
    rig.context = navigation.add_current_waypoint(rig.context, "plant", "motor_front").context
    with pytest.raises(FileExistsError, match="already exists"):
        navigation.begin_waypoint_save(rig.context, "plant", "motor_front")
    navigation.begin_waypoint_capture.assert_not_called()


@pytest.mark.parametrize("mode", ["mapping", "localization"])
def test_waypoint_action_saves_current_tf_after_delayed_post_click_localization(rig, state_rig, mode):
    source = state_rig.source
    source.finish_landmark_capture(state_rig.capture_token)
    source._receive_active_map(String(data="plant"))
    before_click = state_rig.clock.now().nanoseconds / 1e9
    source._receive_localization_pose(localization(before_click))
    state_rig.advance(0.1)
    navigation = rig.navigation
    navigation.observe_runtime(mode, "plant")
    rig.context = navigation.context(rig.context.context_id, rig.context.client_id)
    navigation.begin_waypoint_capture = source.begin_waypoint_capture
    navigation.waypoint_capture_pose = source.waypoint_capture_pose
    navigation.finish_waypoint_capture = source.finish_waypoint_capture
    navigation._monotonic_clock = source._monotonic_clock
    api, handle, coroutine, poll = api_rig(
        rig, operation=NavigationSetupIntent.OPERATION_ADD_CURRENT_WAYPOINT,
    )

    # First delivery after Save is still ineligible if acquisition preceded it.
    state_rig.advance(0.01)
    source._receive_localization_pose(localization(before_click + 0.05))
    poll()
    assert not navigation.map_repository.load("plant").waypoints
    state_rig.buffer.lookup_transform.assert_not_called()

    state_rig.advance(0.1)
    acquired = state_rig.clock.now().nanoseconds / 1e9
    state_rig.advance(1.94)
    source._receive_localization_pose(localization(acquired))
    current_transform = TransformStamped()
    current_transform.header.frame_id = "map"
    current_transform.child_frame_id = "base_link"
    current_transform.header.stamp = state_rig.clock.now().to_msg()
    current_transform.transform.translation.x = 4.2
    current_transform.transform.rotation.w = 1.0
    state_rig.buffer.lookup_transform.return_value = current_transform
    poll()

    final = result(coroutine)
    assert final.state.state == NavigationSetupState.STATE_SUCCEEDED
    saved = navigation.map_repository.get_waypoint("plant", "motor_front")
    assert saved.pose_map.position.x == pytest.approx(4.2)
    assert source._localization_stamp_ns == Time(seconds=acquired).nanoseconds
    assert source._waypoint_capture is None
    assert not navigation._pose_save
    assert not api._pose_waiters
    assert rig.commands.submitted == []
    handle.succeed.assert_called_once()
