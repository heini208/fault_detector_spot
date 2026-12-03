"""Waypoint navigation reads the configured persistent map store."""

from types import SimpleNamespace

import pytest
from fault_detector_spot.navigation.behaviours.set_waypoint_as_goal import (
    SetWaypointAsGoal,
)
from fault_detector_spot.shared.persistence.runtime_paths import default_map_root


@pytest.mark.parametrize("configuration", ["explicit", "blank", "absent"])
def test_waypoint_goal_uses_configured_persistent_map_root(tmp_path, configuration):
    configured = tmp_path / "custom_maps"
    parameters = {}
    if configuration != "absent":
        parameters["navigation.map_root"] = (
            f" {configured} " if configuration == "explicit" else " "
        )
    node = SimpleNamespace(
        has_parameter=lambda name: name in parameters,
        declare_parameter=lambda name, value: parameters.setdefault(name, value),
        get_parameter=lambda name: SimpleNamespace(value=parameters[name]),
    )
    behavior = SetWaypointAsGoal()
    try:
        behavior.setup(node=node)
        expected = configured if configuration == "explicit" else default_map_root()
        assert behavior.repository.maps_dir == expected
    finally:
        behavior.blackboard.unregister_all_keys()
