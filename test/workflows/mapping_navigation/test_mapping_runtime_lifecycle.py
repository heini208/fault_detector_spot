"""BT localization and shutdown use the real runtime with fake OS processes."""

from types import SimpleNamespace

import py_trees
import pytest

from fault_detector_spot.mapping.behaviours.enable_localization import EnableLocalization
from fault_detector_spot.mapping.behaviours.stop_mapping import StopMapping
from workflows.mapping_navigation.test_runtime_managers import runtime  # noqa: F401


def test_stop_mapping_stops_localization_and_navigation_too(runtime, tmp_path):
    manager, _, stops = runtime
    (tmp_path / "plant.db").touch()
    manager.start_localization("plant")
    behavior = StopMapping(manager)

    assert behavior.update() == py_trees.common.Status.RUNNING
    assert manager._runtime_future.result(timeout=2)
    assert behavior.update() == py_trees.common.Status.SUCCESS
    assert not manager.is_running()
    assert not manager.nav2_runtime.is_running()
    assert len(stops) == 2


@pytest.mark.parametrize("requested_map,selected_map", [
    ("routine_map", "other_map"),
    ("routine_map", "routine_map"),
    ("routine_map", None),
    ("", "selected_map"),
])
def test_localization_launches_only_the_requested_map(runtime, tmp_path, requested_map, selected_map):
    manager, launches, _ = runtime
    target = requested_map or selected_map
    (tmp_path / f"{target}.db").touch()
    manager.bb.active_map_name = selected_map
    manager.bb.last_command = SimpleNamespace(map_name=requested_map)
    behavior = EnableLocalization(manager)
    behavior.blackboard = manager.bb

    assert behavior.update() == py_trees.common.Status.RUNNING
    assert manager._runtime_future.result(timeout=2)
    assert behavior.update() == py_trees.common.Status.SUCCESS
    assert manager.bb.active_map_name == target
    assert manager.is_localization_running()
    assert len(launches) == 2  # One RTAB-Map launch and one Nav2 launch.
    assert f"db_path:={tmp_path / (target + '.db')}" in launches[0]


@pytest.mark.parametrize("failure,detail", [
    ("dead_process", "RTAB-Map stopped"),
    ("wrong_map", "without selecting 'plant'"),
])
def test_localization_completion_requires_live_runtime_on_requested_map(runtime, tmp_path, failure, detail):
    manager, _, _ = runtime
    (tmp_path / "plant.db").touch()
    manager.bb.last_command = SimpleNamespace(map_name="plant")
    behavior = EnableLocalization(manager)
    behavior.blackboard = manager.bb
    assert behavior.update() == py_trees.common.Status.RUNNING
    assert manager._runtime_future.result(timeout=2)
    if failure == "dead_process":
        manager.process.alive = False
    else:
        manager.bb.active_map_name = "another_map"

    assert behavior.update() == py_trees.common.Status.FAILURE
    assert detail in behavior.feedback_message
