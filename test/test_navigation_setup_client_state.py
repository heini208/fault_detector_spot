"""07.01–07.05: navigation feedback preserves observed state and saved choices."""

from unittest.mock import Mock

import pytest
from fault_detector_msgs.msg import NavigationSetupIntent as Intent, NavigationSetupState as State
from fault_detector_spot.ui.ros import navigation_setup_client as module


@pytest.fixture
def client(monkeypatch):
    monkeypatch.setattr(module, "ActionClient", Mock())
    value = module.NavigationSetupClient(Mock(), "ui")
    received = []
    value.state_changed.connect(received.append)
    yield value, received
    value.destroy()


def state(**changes):
    fields = dict(client_id="ui", context_id="context", revision=1,
                  operation=Intent.OPERATION_OPEN, state=State.STATE_READY)
    fields.update(changes)
    return State(**fields)


@pytest.mark.parametrize("operation,code,mode", [
    pytest.param(Intent.OPERATION_START_MAPPING, State.STATE_RUNNING, State.MODE_NONE,
                 id="mapping-not-yet-started"),
    pytest.param(Intent.OPERATION_START_LOCALIZATION, State.STATE_FAILED, State.MODE_NONE,
                 id="localization-failed"),
    pytest.param(Intent.OPERATION_STOP_MAPPING, State.STATE_FAILED, State.MODE_MAPPING,
                 id="failed-stop-still-mapping"),
])
def test_runtime_feedback_keeps_maps_and_reports_observed_mode(client, operation, code, mode):
    adapter, received = client
    adapter._receive_state(state(map_names=["plant", "workshop"]))
    update = state(revision=2, operation=operation, state=code, mode=mode)

    adapter._receive_state(update)

    assert received[-1].map_names == ["plant", "workshop"]
    assert received[-1].mode == mode
    assert update.map_names == []  # Rendering must not change the received ROS message.
    adapter._receive_state(state(revision=3, map_names=[]))
    assert received[-1].map_names == []  # An authoritative empty catalogue removes old maps.


@pytest.mark.parametrize("change", [
    pytest.param(dict(mode=State.MODE_MAPPING), id="mode"),
    pytest.param(dict(active_map="plant"), id="active-map"),
    pytest.param(dict(runtime_error="Localization unavailable"), id="runtime-error"),
    pytest.param(dict(waypoint_names=["loading-bay"]), id="waypoints"),
    pytest.param(dict(landmark_names=["tag-7"]), id="landmarks"),
])
def test_changed_visible_state_is_emitted_even_without_a_new_revision(client, change):
    adapter, received = client
    adapter._receive_state(state())
    update = state(**change)

    adapter._receive_state(update)
    adapter._receive_state(update)

    assert received == [state(), update]


def test_unavailable_server_reports_save_rejection_but_open_retries_quietly(client):
    adapter, _ = client
    adapter._action_client.server_is_ready.return_value = False
    rejected = []
    adapter.request_rejected.connect(rejected.append)
    assert adapter.open() is None
    assert rejected == []

    adapter.context_id = "context"
    intent = Intent(operation=Intent.OPERATION_ADD_CURRENT_WAYPOINT,
                    map_name="plant", waypoint_name="motor_front")
    assert adapter.execute(intent) is None
    assert len(rejected) == 1
    assert "unavailable" in rejected[0]
    adapter._action_client.send_goal_async.assert_not_called()
