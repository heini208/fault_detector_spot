"""A/B/C playback through real execution/acquisition owners and measurement files.

Only ROS delivery, time, sensor-head acknowledgements and physical motion are
scripted. Custom points keep this check about visit/recording attribution;
surface approach and physical placement have separate verification evidence.
"""

from concurrent.futures import Future
from dataclasses import replace
import json
from types import SimpleNamespace

import py_trees
import pytest
from fault_detector_msgs.msg import CommandStatus
from fault_detector_msgs.srv import ProbePointExecutionStep, SetSensorAcquisition
from rclpy.time import Time
from sensor_msgs.msg import MagneticField

from fault_detector_spot.application.api.probe_point_execution_api import ProbePointExecutionApi
from fault_detector_spot.application.behaviour_tree.behaviours.buffer_and_status_publisher import BufferStatusPublisher
from fault_detector_spot.application.behaviour_tree.behaviours.command_manager import CommandManager
from fault_detector_spot.application.behaviour_tree.behaviours.command_subscriber import CommandSubscriber
from fault_detector_spot.application.behaviour_tree.command_status_ledger import CommandStatusLedger
from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.application.commanding.semantic_command import InspectionSelection, SemanticCommand
from fault_detector_spot.application.coordinators.sensor_acquisition_coordinator import SensorAcquisitionCoordinator, SensorAcquisitionStatus
from fault_detector_spot.application.recording.recorded_step import RecordedStep
from fault_detector_spot.application.ros.command_request_adapter import command_request_from_message
from fault_detector_spot.application.ros.command_transport import RosCommandTransport
from fault_detector_spot.inspection.behaviours.execute_probe_point import ExecuteProbePoint
from fault_detector_spot.inspection.measurement import MeasurementRepository
from fault_detector_spot.inspection.model.sensor_models import SensorChannel
from fault_detector_spot.inspection.repository.sensor_repository import SensorRepository
from fault_detector_spot.manipulation.arm_movement_result import ArmMovementOutcome as Outcome, ArmMovementUpdate
from probe_execution_fixtures import pose
from workflows.inspection_execution.test_saved_probe_queue import queue_rig
from workflows.inspection_execution.test_semantic_record_manager import RecordingStorageHarness
from workflows.runtime.test_command_ros_transport import FakeNode, FakeTimer


TOPIC = "/sensors/bmm150_01/magnetic_field"
START_NS = 1_788_371_731_438_271_923


class PhysicalExecutor:
    """Report hardware outcomes independently of command/recording status."""

    active = False
    safe_approach_speed = None
    guarded_probe_execution = None

    def __init__(self, scenario):
        self.scenario = scenario
        self.position = (0.4, 0.0)
        self.execution_idle = True
        self.events = []
        self.tag_state_source = SimpleNamespace(motion_tag=lambda _id: object())

    def tag_probe(self, step, **_kwargs):
        target = (step.offset.pose.position.x, step.offset.pose.position.y)
        self.events.append(("move", target))
        if target == (0.05, 0.2) and self.scenario in ("confirmed_skip", "unconfirmed_stop"):
            self.execution_idle = False
            return ArmMovementUpdate(Outcome.CONTACT, "B obstructed")
        self.position = target
        return ArmMovementUpdate(Outcome.SUCCESS, "reached")

    def capture_probe_checkpoint(self, _sensor):
        return self.position

    def restore_probe_checkpoint(self, checkpoint, **_kwargs):
        assert self.execution_idle, "Recovery motion requires a confirmed stop"
        self.events.append(("restore", checkpoint))
        self.position = checkpoint
        return ArmMovementUpdate(Outcome.SUCCESS, "restored")

    def confirm_stop(self):
        self.events.append(("stop", self.position))
        self.execution_idle = self.scenario != "unconfirmed_stop"
        return ArmMovementUpdate(
            Outcome.SUCCESS if self.execution_idle else Outcome.STOP_UNCONFIRMED,
            "stop acknowledgement",
        )


class InspectionBus(FakeNode):
    """Deterministic ROS boundary; services still invoke the real API handlers."""

    def __init__(self, motion):
        super().__init__(auto_discovery=False)
        self.motion = motion
        self.now_ns = START_NS
        self.services = {}
        self.parameters = {}
        self.head_calls = []
        self.logger.warning = self.logger.error

    def create_service(self, service_type, name, callback, **_kwargs):
        self.services[name] = (service_type, callback)
        return name

    def destroy_service(self, name):
        self.services.pop(name)

    def create_client(self, service_type, name, **_kwargs):
        if service_type not in (ProbePointExecutionStep, SetSensorAcquisition):
            return self.status_client

        def call(request):
            future = Future()
            if service_type is SetSensorAcquisition:
                self.head_calls.append((request, future, self.now_ns,
                                        self.motion.position, len(self.motion.events)))
            else:
                _, handler = self.services[name]
                future.set_result(handler(request, service_type.Response()))
            return future

        return SimpleNamespace(service_is_ready=lambda: True, call_async=call)

    def create_timer(self, _period, callback, **_kwargs):
        timer = FakeTimer(callback)
        timer.reset = lambda: setattr(timer, "cancelled", False)
        self.timers.append(timer)
        return timer

    def destroy_timer(self, timer):
        self.timers.remove(timer)

    def get_clock(self):
        return SimpleNamespace(now=lambda: Time(nanoseconds=self.now_ns))

    def has_parameter(self, name):
        return name in self.parameters

    def declare_parameter(self, name, default):
        self.parameters[name] = default

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def sample(self, value, *, stamp_ns=None):
        message = MagneticField()
        message.header.stamp = Time(nanoseconds=self.now_ns - 1_000_000 if stamp_ns is None else stamp_ns).to_msg()
        message.magnetic_field.x = float(value)
        self.subscriptions[TOPIC](message)


@pytest.mark.parametrize("scenario,expected_records", [
    ("success", [("A", "complete"), ("B", "complete"), ("C", "complete")]),
    ("acquisition_retry", [("A", "complete"), ("B", "failed"), ("B", "complete"), ("C", "complete")]),
    ("confirmed_skip", [("A", "complete"), ("C", "complete")]),
    ("unconfirmed_stop", [("A", "complete")]),
], ids=["success", "acquisition-retry", "confirmed-skip", "unconfirmed-stop"])
def test_three_point_playback_preserves_measurement_identity_and_stop_gates(
    queue_rig, tmp_path, monkeypatch, scenario, expected_records,
):
    for name in ("storage", "metadata", "clients"):
        monkeypatch.setattr(py_trees.blackboard.Blackboard, name, {})
    rig = queue_rig
    definition = rig.objects.load("motor_a")
    routine = definition.get_routine("scan")
    routine.probe_points = [replace(
        routine.probe_points[0], probe_point_id=letter, display_name=letter,
        fully_custom=True, pre_approach_path=[], final_probe_path=[],
        aligned_preapproach_pose_object=pose(0.1, y=y),
        final_probe_pose_object=pose(0.05, y=y),
    ) for letter, y in zip("ABC", (0.1, 0.2, 0.3))]
    rig.objects.save(definition)
    rig.state_source.object_pose_execution = lambda _tag: pose(10.0)
    sensors = SensorRepository(tmp_path / "sensors")
    sensors.update(replace(sensors.load("bmm150_01"), channels=(SensorChannel(
        channel_id="magnetic_field", topic=TOPIC, message_type="sensor_msgs/msg/MagneticField",
    ),)))
    attachment_revision = rig.attachments.require_motion_attachment().attachment_revision
    motion = PhysicalExecutor(scenario)
    bus = InspectionBus(motion)
    recordings = tmp_path / "measurements"
    acquisition = SensorAcquisitionCoordinator(
        node=bus, measurement_repository=MeasurementRepository(recordings),
        sensor_attachment_controller=rig.attachments, sensor_repository=sensors,
    )
    api = ProbePointExecutionApi(bus, rig.commands, rig.probe, acquisition,
                                 clock=lambda: (bus.now_ns - START_NS) / 1e9)
    transport = RosCommandTransport(bus, rig.commands)
    ledger = CommandStatusLedger()
    ledger.activate()
    status, accepting, unresolved = ledger.query_snapshot("", "")
    bus.status_client.calls[0][1].set_result(SimpleNamespace(
        status=status, accepting_commands=accepting, unresolved_request_ids=unresolved,
    ))
    subscriber = CommandSubscriber(defer_subscription=True, status_ledger=ledger)
    manager = CommandManager()
    action = ExecuteProbePoint("Inspect saved point", robot_command_resources=SimpleNamespace(
        get_arm_movement_executor=lambda *_args, **_kwargs: motion,
        get_probe_surface_source=lambda _node: object(),
    ))
    tree = py_trees.decorators.StatusToBlackboard(
        "Inspection status", action, variable_name="command_tree_status",
    )
    publisher = BufferStatusPublisher(status_ledger=ledger, execution_idle=lambda: (
        motion.execution_idle and acquisition.recording_stopped
    ))
    for owner in (subscriber, manager, action, publisher):
        owner.setup(node=bus)
    # Share the fake topic sink; process-session ownership has separate tests.
    subscriber.request_status_publisher = publisher.structured_status_pub
    playback = RecordingStorageHarness(tmp_path / "playback")
    playback.repository.save("ABC", [RecordedStep(SemanticCommand(
        CommandID.EXECUTE_PROBE_POINT, wait_time=0.2, retries=1,
        inspection=InspectionSelection("motor_a", "scan", letter),
    ), skip_block=index) for index, letter in enumerate("ABC", 1)])
    playback.control("play", "ABC")

    submitted = dispatched = reported = normalized = 0
    samples = {}
    retry_used = False
    stale_request_checked = False
    try:
        for _ in range(150):
            bus.now_ns += 100_000_000
            # Deliver queued messages only after the sender has finished its callback.
            for message in playback.command_submission_pub.messages[submitted:]:
                assert transport.submit_message(message)
                submitted += 1
            dispatches = bus.publishers["fault_detector/_internal/commands/request"].messages
            for message in dispatches[dispatched:]:
                subscriber.append_request_to_buffer(message)
                dispatched += 1
                if dispatched == 3:
                    # A late RECORD request for A cannot start another measurement at C.
                    old = ProbePointExecutionStep.Request(
                        request_id=dispatches[0].request_id, operation=ProbePointExecutionStep.Request.RECORD,
                    )
                    client = bus.create_client(ProbePointExecutionStep, "fault_detector/_internal/probe_point_execution")
                    assert not client.call_async(old).result().success
                    stale_request_checked = True
            subscriber.update()
            manager.update()
            tree.tick_once()
            for request, future, sent_at, position, event_count in list(bus.head_calls):
                if future.done() or sent_at == bus.now_ns:
                    continue
                assert len(motion.events) == event_count, "Motion before sensor-head acknowledgement"
                success = not (request.enabled and position == (0.05, 0.2)
                               and scenario == "acquisition_retry" and not retry_used)
                if not success:
                    retry_used = True
                if not request.enabled:
                    # Data arriving after source stop must not enter this or a later file.
                    bus.sample(-999)
                    assert not acquisition.recording_stopped
                    latest = max((json.loads(p.read_text()) for p in recordings.rglob("metadata.json")),
                                 key=lambda data: data["started_at_ns"])
                    assert latest["completion_state"] == "recording"
                    assert latest["finished_at_ns"] is None
                    value = round(position[1] * 10)
                    if value in samples:
                        assert sent_at - samples[value] >= 200_000_000
                future.set_result(SetSensorAcquisition.Response(success=success, detail="scripted head"))
                if request.enabled and success:
                    assert position[0] == 0.05, "Acquisition requires the final measurement pose"
                    value = round(position[1] * 10)
                    if value != 1:
                        # A packet captured at A can arrive through the live subscription at B/C.
                        bus.sample(1, stamp_ns=samples[1] - 1_000_000)
                        assert acquisition.snapshot().status is SensorAcquisitionStatus.STARTING
                    bus.sample(value)
                    samples[value] = bus.now_ns
            for timer in bus.timers:
                if not timer.cancelled:
                    timer.callback()
            publisher.update()
            for message in publisher.structured_status_pub.messages[reported:]:
                transport.handle_command_status(message)
                reported += 1
            statuses = bus.publishers["fault_detector/_internal/commands/status"].messages
            for message in statuses[normalized:]:
                playback.handle_playback_status(message)
                normalized += 1
            if playback.playback_state_pub.messages[-1].data is False:
                break
            if statuses[-1].state == CommandStatus.STATE_UNKNOWN:
                break
        else:
            pytest.fail(f"Inspection did not settle: {action.feedback_message}")

        requests = [command_request_from_message(m) for m in playback.command_submission_pub.messages]
        held = scenario == "unconfirmed_stop"
        assert [r.command.inspection.probe_point_id for r in requests] == list("AB" if held else "ABC")
        assert len({r.request_id for r in requests}) == len(requests)
        assert [m.data for m in playback.playback_state_pub.messages] == ([True] if held else [True, False])
        assert rig.commands.active_request_id == (requests[1].request_id if held else "")
        b_status = [s for s in statuses if s.request_id == requests[1].request_id][-1]
        assert b_status.state == (CommandStatus.STATE_UNKNOWN if held else
                                  CommandStatus.STATE_FAILED if scenario == "confirmed_skip" else
                                  CommandStatus.STATE_SUCCEEDED)
        assert b_status.execution_idle is (not held)
        assert b_status.continuation_safe is (scenario == "confirmed_skip")
        assert not b_status.retry_safe  # Playback must not repeat the compound command.
        for request in requests[::2]:  # A, and C when continuation was permitted.
            terminal = [s for s in statuses if s.request_id == request.request_id][-1]
            assert terminal.state == CommandStatus.STATE_SUCCEEDED and terminal.execution_idle
        assert [call[0].enabled for call in bus.head_calls] == [True, False] * len(expected_records)
        assert motion.events.count(("move", (0.05, 0.2))) == (2 if scenario == "confirmed_skip" else 1)
        assert sum(kind == "stop" for kind, _ in motion.events) == {
            "success": 0, "acquisition_retry": 1, "confirmed_skip": 2, "unconfirmed_stop": 1,
        }[scenario]
        if held:
            assert motion.events[-1][0] == "stop"
        else:
            assert motion.position == (0.3, 0.0)
            assert stale_request_checked

        reader = MeasurementRepository(recordings)
        records = []
        for path in sorted(recordings.rglob("metadata.json")):
            metadata = json.loads(path.read_text())
            record = reader.load(object_id="motor_a", routine_id="scan",
                                 probe_point_id=path.parents[2].name, sensor_id="bmm150_01",
                                 started_at_ns=metadata["started_at_ns"])
            records.append(record)
            assert record.attachment_revision == attachment_revision
            assert record.finished_at_ns > record.started_at_ns >= START_NS
            lines = reader.get_channel_path(record, "magnetic_field").read_text().splitlines()
            expected_count = int(record.completion_state.value == "complete")
            assert record.sample_counts == {"magnetic_field": expected_count}
            assert len(lines) == expected_count
            if lines:
                sample = json.loads(lines[0])
                value = {"A": 1, "B": 2, "C": 3}[record.probe_point_id]
                assert sample["data"]["magnetic_field"]["x"] == value
                assert sample["receive_time_ns"] == samples[value]
                assert sample["source_time_ns"] == samples[value] - 1_000_000
                assert record.started_at_ns <= sample["source_time_ns"] < record.finished_at_ns
        assert [(r.probe_point_id, r.completion_state.value) for r in records] == expected_records
        assert len({r.started_at_ns for r in records}) == len(records)
        assert acquisition.recording_stopped
    finally:
        api.close()
        acquisition.close(stop_unconfirmed=True)
        transport.close()
