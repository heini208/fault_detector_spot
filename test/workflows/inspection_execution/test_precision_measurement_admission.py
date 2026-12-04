"""Saved precision arrival gates recording despite successful action feedback.

ROS delivery, action results, force baseline and TF observations are scripted;
saved command construction, geometry, pose verification and acquisition are real.
"""

from dataclasses import replace
import json
from types import SimpleNamespace

import py_trees
import pytest
from action_msgs.msg import GoalStatus
from fault_detector_msgs.msg import OperationalIntent, TagElement
from fault_detector_msgs.srv import SetSensorAcquisition

from fault_detector_spot.application.api.probe_point_execution_api import ProbePointExecutionApi
from fault_detector_spot.application.behaviour_tree.behaviours.command_manager import CommandManager
from fault_detector_spot.application.behaviour_tree.behaviours.command_subscriber import CommandSubscriber
from fault_detector_spot.application.coordinators.sensor_acquisition_coordinator import SensorAcquisitionCoordinator
from fault_detector_spot.inspection.behaviours.execute_probe_point import ExecuteProbePoint
from fault_detector_spot.inspection.measurement import MeasurementRepository
from fault_detector_spot.inspection.model.sensor_models import SensorChannel, sensor_probe_frame
from fault_detector_spot.inspection.repository.sensor_repository import SensorRepository
from fault_detector_spot.manipulation.arm_state_source import ArmStowState, HandForceSample
from probe_execution_fixtures import pose
from workflows.inspection_execution.test_inspection_measurement_workflow import InspectionBus, START_NS, TOPIC
from workflows.inspection_execution.test_saved_probe_queue import queue_rig
from workflows.operator_control.test_arm_movement_executor import (
    FakeArmStateSource, FakeArmStopServiceClient, FakeGoalHandle, FakeTransformer,
    ManualClock, ManualFuture, capture_builder, executor_with_client, hand_velocity_sample, transform,
)
from workflows.planning_safety.test_guarded_arm_movement_executor import ImmediateBaseline, FixedForcePolicy


@pytest.mark.parametrize("position_error,yaw_error,allowed,retry", [
    pytest.param(0.004, 0.009, True, False, id="within-tolerance"),
    pytest.param(0.012, 0.0, False, False, id="wrong-position"),
    pytest.param(0.0, 0.02, False, False, id="wrong-orientation"),
    pytest.param(0.004, 0.009, True, True, id="retry-within-tolerance"),
    pytest.param(0.008, 0.0, False, True, id="retry-wrong-position"),
    pytest.param(0.0, 0.018, False, True, id="retry-wrong-orientation"),
])
def test_saved_precision_arrival_gates_measurement(queue_rig, tmp_path, monkeypatch, position_error, yaw_error, allowed, retry):
    for name in ("storage", "metadata", "clients"):
        monkeypatch.setattr(py_trees.blackboard.Blackboard, name, {})
    rig = queue_rig
    definition = rig.objects.load("motor_a")
    point = definition.get_routine("scan").get_probe_point("custom_1")
    point.pre_approach_path = point.final_probe_path = []
    point.aligned_preapproach_pose_object = pose(0.1)
    point.final_precision_mode = True
    point.final_position_tolerance_m = 0.005
    point.orientation_tolerance_rad = 0.01  # Tighter than the generic precision default.
    rig.objects.save(definition)
    rig.state_source.object_pose_execution = lambda _tag: pose()
    sensors = SensorRepository(tmp_path / "sensors")
    sensors.update(replace(sensors.load("bmm150_01"), channels=(SensorChannel(
        channel_id="magnetic_field", topic=TOPIC, message_type="sensor_msgs/msg/MagneticField",
    ),)))
    clock = ManualClock()
    bus = InspectionBus(SimpleNamespace(position=(0.4, 0.0), events=[]))
    state = FakeArmStateSource(ArmStowState.DEPLOYED)
    state.hand_force_sample = lambda: HandForceSample(clock.now, 1.0, 2.0, 3.0)
    probe_frame = sensor_probe_frame("bmm150_01")
    tf = FakeTransformer({
        ("flat_body", "body"): transform("flat_body", "body"),
        ("odom", "flat_body"): transform("odom", "flat_body"),
        ("odom", "body"): transform("odom", "body"),
        ("hand", probe_frame): transform("hand", probe_frame, x=0.2, y=0.01, z=-0.02),
    })
    tf._tf_buffer = SimpleNamespace(can_transform=lambda target, source, _time: (
        target == source or (target, source) in tf.transforms
    ))
    tag = TagElement()
    tag.id, tag.pose.header.frame_id, tag.pose.pose.orientation.w = 2, "body", 1.0

    class Baseline(ImmediateBaseline):
        def start(self):
            update = super().start()
            return replace(update, baseline=replace(update.baseline, last_received_at=clock.now))

    stop = FakeArmStopServiceClient()
    executor, client = executor_with_client(
        tf, arm_state_source=state, arm_stop_service_client=stop, monotonic_clock=clock,
        tag_state_source=SimpleNamespace(motion_tag=lambda _id: tag),
        force_baseline_sampler=Baseline(), force_contact_policy=FixedForcePolicy(),
    )
    state.node = bus  # Poll synchronously; expose ROS time for pose freshness.
    capture_builder(monkeypatch)
    recordings = tmp_path / "measurements"
    acquisition = SensorAcquisitionCoordinator(
        node=bus, measurement_repository=MeasurementRepository(recordings),
        sensor_attachment_controller=rig.attachments, sensor_repository=sensors,
    )
    api = ProbePointExecutionApi(bus, rig.commands, rig.probe, acquisition, clock=clock)
    subscriber = CommandSubscriber(defer_subscription=True)
    manager = CommandManager()
    action = ExecuteProbePoint("Verify precision before recording", robot_command_resources=SimpleNamespace(
        get_arm_movement_executor=lambda *_args, **_kwargs: executor,
        get_probe_surface_source=lambda _node: object(),
    ))
    for owner in (subscriber, manager, action):
        owner.setup(node=bus)
    operation = rig.app.prepare_operation(OperationalIntent(
        intent=OperationalIntent.INTENT_EXECUTE_PROBE_POINT, object_id="motor_a",
        routine_id="scan", probe_point_id="custom_1", duration_sec=1.5, retries=int(retry),
    ), "operator_ui")
    rig.app.submit(operation)
    subscriber.fire_request(operation.request)
    manager.update()

    # Independent observations: safe -> aligned -> final; acquisition retry
    # restores the checkpoint then repeats the final target. Persistent error
    # permits coarse recovery but must fail precision before another recording.
    final_positions = [0.05, 0.05] if retry else []
    if not allowed:
        final_positions += [0.05] + ([0.05] if retry else [])  # Correction, then recovery.
    observed_positions = iter([0.3, 0.1, 0.05, *final_positions, 0.1, 0.3])
    position, yaw, completed_goals = 0.4, 0.0, 0
    feedback = []
    try:
        for _ in range(250):
            clock.now += 0.1
            bus.now_ns = START_NS + round(clock.now * 1e9)
            state.velocity = hand_velocity_sample(clock.now)
            for frame in ("odom", "flat_body", "body"):
                observed = transform(frame, probe_frame, x=position, yaw=yaw)
                observed.header.stamp = bus.get_clock().now().to_msg()
                tf.transforms[(frame, probe_frame)] = observed
            action.tick_once()
            feedback.append(action.feedback_message)
            if len(client.sent_goals) > completed_goals:
                nominal = next(observed_positions)
                position = nominal + (position_error if nominal == 0.05 else 0.0)
                yaw = yaw_error if nominal == 0.05 else 0.0
                if retry and completed_goals == 2:
                    position, yaw = 0.054, 0.009  # Initially accepted; distinct from saved target.
                result = ManualFuture()
                result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                                  result=SimpleNamespace(success=True)))
                client.send_future.set_result(FakeGoalHandle(result_future=result))
                client.send_future = ManualFuture()
                completed_goals += 1
            if stop.requests and not stop.future.done():
                stop.future.set_result(SimpleNamespace(success=True))
            for request, future, *_ in list(bus.head_calls):
                if not future.done():
                    success = not (retry and request.enabled and len(bus.head_calls) == 1)
                    future.set_result(SetSensorAcquisition.Response(success=success, detail="head response"))
            # A fresh physical sample is available on every tick, including at
            # the wrong pose; only an admitted recording subscribes to it.
            if TOPIC in bus.subscriptions:
                bus.sample(7.0)
            for timer in list(bus.timers):
                if not timer.cancelled:
                    timer.callback()
            if action.status is not py_trees.common.Status.RUNNING:
                break
        else:
            pytest.fail(f"Inspection did not settle: {action.feedback_message}")

        assert completed_goals >= 3, "\n".join(feedback)  # Final motion reported success too.
        assert [request.enabled for request, *_ in bus.head_calls] == [True, False] * (int(retry) + int(allowed))
        assert action.status is (py_trees.common.Status.SUCCESS if allowed else py_trees.common.Status.FAILURE), "\n".join(feedback)
        records = sorted((json.loads(p.read_text()) for p in recordings.rglob("metadata.json")),
                         key=lambda r: r["started_at_ns"])
        assert [r["completion_state"] for r in records] == (["failed"] if retry else []) + (["complete"] if allowed else [])
        for record in records:
            assert record["probe_point_id"] == "custom_1"
            assert (record["sample_counts"]["magnetic_field"] > 0) is (record["completion_state"] == "complete")
        if not allowed:
            assert any("Precision pose failed" in message for message in feedback), feedback
        assert acquisition.recording_stopped and executor.execution_idle
    finally:
        api.close()
        acquisition.close(stop_unconfirmed=True)
