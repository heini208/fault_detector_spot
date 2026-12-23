"""Keep localization input active while commands remain running."""

from types import SimpleNamespace

import py_trees
from geometry_msgs.msg import PoseWithCovarianceStamped
from rtabmap_msgs.msg import Info

from fault_detector_spot.application.behaviour_tree import runner
from fault_detector_spot.navigation.localization_node import LocalizationEstimates


def test_estimates_preserve_original_messages_without_tree_ticks():
    callbacks = {}
    source = LocalizationEstimates(SimpleNamespace(
        create_subscription=lambda kind, topic, callback, qos: callbacks.update({topic: callback}),
    ))
    info = Info()
    info.header.stamp.sec = 12
    callbacks["/info"](info)
    assert source.info is info and source.pose is None
    pose = PoseWithCovarianceStamped()
    pose.header.stamp.sec = 12
    pose.pose.covariance[0] = 0.05
    callbacks["/localization_pose"](pose)
    assert source.pose is pose and source.info is info


def test_actual_root_ticks_successful_input_and_publishing_during_command(monkeypatch):
    counts = {"input": 0, "command": 0, "publisher": 0}

    class CountTicks(py_trees.behaviour.Behaviour):
        def update(self):
            counts[self.name] += 1
            if self.name == "command":
                return py_trees.common.Status.RUNNING
            return py_trees.common.Status.SUCCESS

    ledgers = []

    def sharing_ledger(name, status_ledger):
        ledgers.append(status_ledger)
        return CountTicks(name)

    monkeypatch.setattr(runner, "build_command_input", lambda node, status_ledger: sharing_ledger("input", status_ledger))
    monkeypatch.setattr(runner, "build_command_execution", lambda node, **kwargs: CountTicks("command"))
    monkeypatch.setattr(runner, "build_command_output", lambda node, status_ledger: sharing_ledger("publisher", status_ledger))
    root = runner.create_behavior_tree(object())
    assert len(ledgers) == 2 and ledgers[0] is ledgers[1]
    for _ in range(10):
        root.tick_once()
        assert root.status == py_trees.common.Status.RUNNING
    assert counts == {"input": 10, "command": 10, "publisher": 10}


def test_command_branches_complete_queued_waits_without_tf_or_tags(monkeypatch):
    from unittest.mock import Mock
    from rclpy.time import Time
    from fault_detector_spot.application.commanding.command_ids import CommandID
    from fault_detector_spot.application.commanding.localization_interlock import LocalizationInterlock
    from fault_detector_spot.application.behaviour_tree.commands.wait_command import WaitCommand

    node = Mock()
    node.get_clock.return_value.now.return_value = Time(seconds=1)
    helper = SimpleNamespace(
        robot_command_resources=SimpleNamespace(),
        execution_idle=lambda: True, interlock=LocalizationInterlock(lambda: True),
    )
    monkeypatch.setattr(runner, "get_helper_container", lambda _: helper)
    monkeypatch.setattr(runner, "build_command_tree", lambda _: runner.WaitForDuration())
    py_trees.blackboard.Blackboard.clear()
    try:
        root = runner.create_behavior_tree(node)
        assert [branch.name for branch in root.children] == [
            "Command Input", "Command Execution", "Command Output",
        ]
        for item in root.iterate():
            item.setup(node=node)
        manager = root.children[1].children[0]
        for request_id in ("first", "second"):
            command = WaitCommand(CommandID.WAIT_TIME, Time().to_msg(), 0.0)
            command.request_id = request_id
            manager.blackboard.command_buffer.append(command)
        for request_id in ("first", "second"):
            root.tick_once()
            assert manager.blackboard.last_command.request_id == request_id
            assert manager.blackboard.command_tree_status == py_trees.common.Status.SUCCESS
            assert node.create_publisher.return_value.publish.call_args.args[0].request_id == request_id
        root.tick_once()
        assert helper.interlock.idle_generation() is not None
    finally:
        py_trees.blackboard.Blackboard.clear()


def test_localization_failure_closes_dispatch_before_executor_shutdown():
    from unittest.mock import Mock
    import pytest
    from fault_detector_spot.application.commanding.localization_interlock import LocalizationInterlock
    from fault_detector_spot.navigation.localization_node import LocalizationNode

    gate = LocalizationInterlock(lambda: True)
    recovery = Mock(interlock=gate)
    recovery.update.side_effect = RuntimeError("localization failure")
    with pytest.raises(RuntimeError, match="localization failure"):
        LocalizationNode._supervise(Mock(recovery=recovery))
    assert not gate.begin_command()
    assert gate.begin_command(cancel=True)
