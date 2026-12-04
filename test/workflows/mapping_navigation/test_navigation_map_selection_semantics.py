"""Tests for navigation map selection semantics."""

from types import SimpleNamespace

import pytest
from PyQt5.QtCore import QCoreApplication, QEvent
from PyQt5.QtWidgets import QApplication
from fault_detector_msgs.msg import NavigationSetupIntent
from fault_detector_spot.application.coordinators.navigation_setup_coordinator import MODE_MAPPING, MODE_LOCALIZATION
from navigation_setup_test_support import coordinator


@pytest.fixture
def application():
    app = QApplication.instance() or QApplication([])
    previous_widgets = set(app.topLevelWidgets())
    yield app
    for widget in set(app.topLevelWidgets()) - previous_widgets:
        widget.hide()
        widget.deleteLater()
    QCoreApplication.sendPostedEvents(None, QEvent.DeferredDelete)


@pytest.mark.parametrize("create_and_select", [False, True], ids=["select-existing", "create-and-select"])
def test_selecting_a_map_while_stopped_does_not_command_the_robot(tmp_path, create_and_select):
    navigation, commands = coordinator(tmp_path)
    context = navigation.open_context("navigation-ui").context
    if create_and_select:
        selected = navigation.create_and_select_map(context, "plant")
    else:
        created = navigation.create_map_definition(context, "plant")
        selected = navigation.select_map(created.context, "plant")
    assert selected.active_map == "plant"
    assert selected.map_names == ("plant",)
    assert commands.submitted == []



@pytest.mark.parametrize("mode", [MODE_MAPPING, MODE_LOCALIZATION])
def test_select_map_requires_stopped_runtime(tmp_path, mode):
    navigation, commands = coordinator(tmp_path)
    context = navigation.open_context("navigation-ui").context
    navigation.create_and_select_map(context, "plant")
    navigation.observe_runtime(mode, "plant")
    context = navigation.context(context.context_id, context.client_id)
    with pytest.raises(RuntimeError, match="Stop mapping or localization"):
        navigation.select_map(context, "plant")
    assert commands.submitted == []


def test_select_map_is_not_a_runtime_navigation_operation():
    from fault_detector_spot.application.api import navigation_setup_api

    assert (
        NavigationSetupIntent.OPERATION_SELECT_MAP
        not in navigation_setup_api._RUNTIME_OPERATIONS
    )


def test_navigation_lists_preserve_selected_destination_and_disable_empty_actions(application):
    from fault_detector_msgs.msg import NavigationSetupState
    from fault_detector_spot.ui.navigation.controls import NavigationControls
    sent = []
    ui = SimpleNamespace(
        node=None, visible_tags=[5],
        update_tags_dropdown=lambda widget: widget.addItem('5'),
        set_navigation_mode=lambda active: None,
        execute_operation=sent.append,
    )
    controls = NavigationControls(ui)
    assert not controls.move_to_waypoint_button.isEnabled()
    assert not controls.add_landmark_button.isEnabled()
    state = NavigationSetupState()
    state.active_map = 'plant'
    state.map_names = ['plant']
    state.waypoint_names = ['entrance', 'inspection']
    state.landmark_names = ['Tag_5']
    state.mode = state.MODE_LOCALIZATION
    controls.apply_setup_state(state)
    controls.waypoint_list.setCurrentRow(1)
    controls.apply_setup_state(state)
    controls.move_to_waypoint_button.click()
    assert len(sent) == 1
    assert sent[0].map_name == 'plant'
    assert sent[0].waypoint_name == 'inspection'
    assert controls.add_landmark_button.isEnabled()
    state.active_map = ''
    state.waypoint_names = []
    state.landmark_names = []
    controls.apply_setup_state(state)
    assert not controls.move_to_waypoint_button.isEnabled()
    assert not controls.delete_waypoint_button.isEnabled()
    assert not controls.delete_landmark_button.isEnabled()
    assert not controls.add_landmark_button.isEnabled()


def test_add_current_pose_click_submits_and_keeps_save_feedback_visible(application):
    from PyQt5.QtCore import Qt
    from PyQt5.QtTest import QTest
    from PyQt5.QtWidgets import QVBoxLayout, QWidget
    from unittest.mock import Mock
    from fault_detector_msgs.msg import NavigationSetupState
    from fault_detector_spot.ui.navigation.controls import NavigationControls

    submit = Mock(return_value='request')
    ui = SimpleNamespace(
        node=None, visible_tags=[],
        update_tags_dropdown=lambda widget: None,
        set_navigation_mode=lambda active: None,
        execute_navigation_setup=submit,
    )
    controls = NavigationControls(ui)
    widget = QWidget()
    controls.add_rows(QVBoxLayout(widget))
    state = NavigationSetupState(
        active_map='plant', map_names=['plant'],
        mode=NavigationSetupState.MODE_LOCALIZATION,
    )
    controls.apply_setup_state(state)
    controls.poi_name_field.setText(' motor_front ')
    widget.show()
    application.processEvents()
    QTest.mouseClick(controls.add_waypoint_button, Qt.LeftButton)
    intent = submit.call_args.args[0]
    assert intent.operation == NavigationSetupIntent.OPERATION_ADD_CURRENT_WAYPOINT
    assert intent.map_name == 'plant'
    assert intent.waypoint_name == 'motor_front'
    assert 'Submitting' in controls.waypoint_save_status.text()

    state.operation = intent.operation
    state.state = state.STATE_FAILED
    state.detail = 'Localization estimate is stale'
    controls.apply_setup_state(state)
    controls.update_tags_dropdown()
    assert controls.waypoint_save_status.text() == state.detail

    submit.return_value = None
    QTest.mouseClick(controls.add_waypoint_button, Qt.LeftButton)
    assert 'not submitted' in controls.waypoint_save_status.text()
    widget.close()
