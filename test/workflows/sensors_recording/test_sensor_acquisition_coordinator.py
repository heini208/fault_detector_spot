"""Essential coordinator lifecycle tests."""

from dataclasses import replace
import json
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
from builtin_interfaces.msg import Time
from fault_detector_msgs.msg import SensorAcquisitionState as StateMessage
from fault_detector_msgs.srv import SetSensorAcquisition
from nav_msgs.msg import Odometry
from rclpy.task import Future
from sensor_msgs.msg import MagneticField

from fault_detector_spot.application.api.sensor_acquisition_api import (
    SensorAcquisitionApi,
)
from fault_detector_spot.application.coordinators.sensor_acquisition_coordinator import (
    SensorAcquisitionCoordinator,
    SensorAcquisitionRequest,
    SensorAcquisitionStatus,
)
from fault_detector_spot.inspection.measurement import (
    MeasurementCompletionState,
    MeasurementRepository,
)
from fault_detector_spot.inspection.model.sensor_models import (
    SensorChannel,
    SensorDefinition,
)
from probe_execution_fixtures import pose


START_NS = 1_788_371_731_438_271_923


def definition():
    return SensorDefinition(
        sensor_id="bmm150_probe",
        display_name="BMM150 probe",
        hand_to_probe=pose(),
        channels=(
            SensorChannel(
                channel_id="magnetic_field",
                topic="/sensors/bmm150_probe/magnetic_field",
                message_type="sensor_msgs/msg/MagneticField",
            ),
            SensorChannel(
                channel_id="odometry",
                topic="/odom",
                message_type="nav_msgs/msg/Odometry",
            ),
        ),
    )


def make_coordinator(tmp_path, service_ready=True):
    node = MagicMock()
    now = MagicMock(nanoseconds=START_NS)
    now.to_msg.return_value = Time()
    node.get_clock.return_value.now.return_value = now

    client = MagicMock()
    client.service_is_ready.return_value = service_ready
    start_future, stop_future = Future(), Future()
    client.call_async.side_effect = [start_future, stop_future]
    node.create_client.return_value = client

    attachment = SimpleNamespace(
        sensor_id="bmm150_probe",
        attachment_revision=4,
        has_sensor=True,
    )
    attachments = MagicMock()
    attachments.require_motion_attachment.return_value = attachment
    sensors = MagicMock()
    sensors.load.return_value = definition()
    repository = MeasurementRepository(tmp_path)
    coordinator = SensorAcquisitionCoordinator(
        node=node,
        measurement_repository=repository,
        sensor_attachment_controller=attachments,
        sensor_repository=sensors,
    )
    return coordinator, repository, node, client, start_future, stop_future


def request():
    return SensorAcquisitionRequest(
        object_id="motor_01",
        routine_id="magnetic_scan",
        probe_point_id="bearing_front",
        object_pose_execution=pose(10.0),
    )


def magnetic_sample(timestamp_ns=START_NS):
    sample = MagneticField()
    sample.header.stamp.sec, sample.header.stamp.nanosec = divmod(timestamp_ns, 1_000_000_000)
    return sample


def complete(future, success=True):
    future.set_result(SetSensorAcquisition.Response(success=success, detail="ok"))


def stored(repository, started_at_ns=START_NS):
    return repository.load(
        object_id="motor_01", routine_id="magnetic_scan", probe_point_id="bearing_front",
        sensor_id="bmm150_probe", started_at_ns=started_at_ns,
    )


def topic_callback(node, topic="/sensors/bmm150_probe/magnetic_field"):
    return next(call.args[2] for call in node.create_subscription.call_args_list
                if call.args[1] == topic)


@pytest.mark.parametrize("first", ["acknowledgement", "sample", "completed_future"])
def test_recording_requires_head_readiness_and_confirmed_stop(tmp_path, first):
    coordinator, repository, node, client, started, stopped = make_coordinator(tmp_path)
    publisher = MagicMock()
    node.create_publisher.return_value = publisher
    api = SensorAcquisitionApi(node, coordinator)
    if first == "completed_future":
        complete(started)  # A service reply can precede callback registration.

    assert coordinator.start(request()).status is SensorAcquisitionStatus.STARTING
    topic_callback(node, "/odom")(Odometry())
    assert coordinator.snapshot().status is SensorAcquisitionStatus.STARTING
    sample = magnetic_sample()
    node.get_clock.return_value.now.return_value.nanoseconds = START_NS + 10
    sample.magnetic_field.x = 1.25
    receive = topic_callback(node)
    if first == "acknowledgement":
        complete(started)
        assert coordinator.snapshot().status is SensorAcquisitionStatus.STARTING
    receive(sample)
    if first == "sample":
        assert coordinator.snapshot().status is SensorAcquisitionStatus.STARTING
        complete(started)
    assert coordinator.snapshot().status is SensorAcquisitionStatus.RECORDING

    assert coordinator.stop().status is SensorAcquisitionStatus.STOPPING
    assert not coordinator.recording_stopped
    assert stored(repository).completion_state is MeasurementCompletionState.RECORDING
    receive(sample)  # A queued sample after stop must not enter the file.
    node.get_clock.return_value.now.return_value.nanoseconds = START_NS + 20
    complete(stopped)
    assert coordinator.snapshot().status is SensorAcquisitionStatus.IDLE
    assert coordinator.recording_stopped
    assert [call.args[0].enabled for call in client.call_async.call_args_list] == [True, False]

    saved = stored(repository)
    assert saved.identity == ("motor_01", "magnetic_scan", "bearing_front", "bmm150_probe", START_NS)
    assert saved.attachment_revision == 4
    assert saved.configured_channels == definition().channels
    assert saved.completion_state is MeasurementCompletionState.COMPLETE
    assert saved.finished_at_ns == START_NS + 20
    assert saved.sample_counts == {"magnetic_field": 1, "odometry": 1}
    sample_path = repository.get_channel_path(saved, "magnetic_field")
    row, = [json.loads(line) for line in sample_path.read_text().splitlines()]
    assert row["receive_time_ns"] == START_NS + 10
    assert row["source_time_ns"] == START_NS
    assert row["data"]["magnetic_field"] == {"x": 1.25, "y": 0.0, "z": 0.0}
    states = [call.args[0].state for call in publisher.publish.call_args_list]
    assert StateMessage.STATE_RECORDING in states
    assert states[-1] == StateMessage.STATE_IDLE
    api.close()


def test_offline_head_skips_without_creating_files(tmp_path):
    coordinator, _repository, node, _client, _started, _stopped = (
        make_coordinator(tmp_path, service_ready=False)
    )

    state = coordinator.start(request())

    assert state.status is SensorAcquisitionStatus.IDLE
    assert "offline" in state.detail
    assert not tuple(tmp_path.rglob("metadata.json"))
    node.destroy_client.assert_not_called()


def test_latched_software_stop_blocks_every_coordinator_start_entry(tmp_path):
    coordinator, _, _, client, _, _ = make_coordinator(tmp_path)
    coordinator.latch_software_stop()
    with pytest.raises(RuntimeError, match="Software stop is latched"):
        coordinator.start(request())
    assert not client.call_async.called
    assert not tuple(tmp_path.rglob("metadata.json"))
    coordinator.reset_software_stop()
    assert coordinator.start(request()).status is SensorAcquisitionStatus.STARTING


def test_software_stop_during_preparation_prevents_sensor_start_and_retains_cancelled_metadata(
    tmp_path, monkeypatch,
):
    coordinator, repository, _, client, _, _ = make_coordinator(tmp_path)
    create_sources = coordinator._create_sources

    def stop_during_preparation(*args):
        create_sources(*args)
        coordinator.latch_software_stop()

    monkeypatch.setattr(coordinator, "_create_sources", stop_during_preparation)
    coordinator.start(request())

    assert coordinator.recording_stopped
    assert coordinator.software_stop_latched
    assert not client.call_async.called
    saved = stored(repository)
    assert saved.completion_state is MeasurementCompletionState.CANCELLED
    assert saved.sample_counts["magnetic_field"] == 0


@pytest.mark.parametrize("ordinary_stop_started", [False, True])
def test_latch_alone_preserves_cancelled_metadata_when_head_ack_overtakes_abort_callback(
    tmp_path, ordinary_stop_started,
):
    coordinator, repository, node, _, started, stopped = make_coordinator(tmp_path)
    coordinator.start(request())
    complete(started)
    topic_callback(node)(magnetic_sample())
    if ordinary_stop_started:
        coordinator.stop()
    coordinator.latch_software_stop()
    if not ordinary_stop_started:
        coordinator.stop()  # A timer can request ordinary completion before the abort callback runs.
    complete(stopped)
    saved = stored(repository)
    assert saved.completion_state is MeasurementCompletionState.CANCELLED
    assert saved.sample_counts["magnetic_field"] == 1


def test_sample_write_failure_is_preserved_through_source_and_stop(tmp_path, monkeypatch):
    coordinator, repository, node, client, started, stopped = make_coordinator(tmp_path)
    coordinator.start(request())
    complete(started)
    receive = topic_callback(node)
    receive(magnetic_sample())
    assert coordinator.snapshot().status is SensorAcquisitionStatus.RECORDING
    active = coordinator._session.recording
    stream = repository._open_recordings[active.identity].channel_files["magnetic_field"]

    def fail_write(_line):
        raise OSError("disk full")

    with monkeypatch.context() as patch:
        patch.setattr(stream, "write", fail_write)
        receive(magnetic_sample())
    receive(magnetic_sample())
    coordinator.stop()
    complete(stopped)

    assert coordinator.snapshot().status is SensorAcquisitionStatus.FAILED
    assert "samples could not be saved" in coordinator.snapshot().detail
    saved = stored(repository)
    assert saved.completion_state is MeasurementCompletionState.FAILED
    assert saved.sample_counts["magnetic_field"] == 2
    assert not repository.is_open(active)
    assert coordinator._session is None


@pytest.mark.parametrize("clock_delta", [0, -1_000_000_000], ids=["same-clock", "rewound-clock"])
def test_failed_attempt_is_finalized_and_retry_creates_separate_recording(tmp_path, clock_delta):
    coordinator, repository, node, client, started, stopped = make_coordinator(tmp_path)
    assert coordinator.recording_stopped
    coordinator.start(request())
    complete(started)
    first_sample = coordinator._session.sources[0]._on_first_sample
    topic_callback(node)(magnetic_sample())
    assert coordinator.snapshot().status is SensorAcquisitionStatus.RECORDING
    assert not coordinator.recording_stopped
    coordinator.abort_recording()
    assert not coordinator.recording_stopped
    complete(stopped)
    assert coordinator.recording_stopped
    assert coordinator.snapshot().status is SensorAcquisitionStatus.FAILED
    failed = stored(repository)
    assert failed.completion_state is MeasurementCompletionState.FAILED
    next_started, next_stopped = Future(), Future()
    client.call_async.side_effect = [next_started, next_stopped]
    node.get_clock.return_value.now.return_value.nanoseconds = START_NS + clock_delta
    coordinator.start(request())
    complete(next_started)
    first_sample("magnetic_field", START_NS)  # Late callback from the failed attempt.
    topic_callback(node)(magnetic_sample(START_NS if clock_delta else START_NS - 1))
    assert coordinator.snapshot().status is SensorAcquisitionStatus.STARTING
    topic_callback(node)(magnetic_sample(START_NS + clock_delta))
    assert coordinator.snapshot().status is SensorAcquisitionStatus.RECORDING
    assert coordinator._session.recording.started_at_ns == START_NS + 1
    coordinator.stop()
    complete(next_stopped)
    assert coordinator.recording_stopped
    assert stored(repository, START_NS + 1).completion_state is MeasurementCompletionState.COMPLETE
    assert stored(repository, START_NS + 1).sample_counts["magnetic_field"] == 1
    assert stored(repository).completion_state is MeasurementCompletionState.FAILED


def test_failed_sensor_stop_cannot_be_cleared_to_allow_a_retry(tmp_path):
    coordinator, _, _, _, started, stopped = make_coordinator(tmp_path)
    coordinator.start(request())
    complete(started)
    coordinator.abort_recording()
    complete(stopped, success=False)
    assert not coordinator.recording_stopped
    assert coordinator.stop().status is SensorAcquisitionStatus.FAILED
    with pytest.raises(RuntimeError, match="stop is unconfirmed"):
        coordinator.start(request())


@pytest.mark.parametrize("phase", ["starting", "recording", "stopping", "failed"])
def test_software_stop_retains_interrupted_measurement_and_requests_shutdown_once(tmp_path, phase):
    coordinator, repository, node, client, started, stopped = make_coordinator(tmp_path)
    coordinator.start(request())
    if phase != "starting":
        complete(started)
        topic_callback(node)(magnetic_sample())
    if phase == "stopping":
        coordinator.stop()
    elif phase == "failed":
        coordinator.abort_recording()

    coordinator.stop(cancelled=True)
    coordinator.stop(cancelled=True)
    assert not coordinator.recording_stopped
    assert [call.args[0].enabled for call in client.call_async.call_args_list] == [True, False]
    if phase == "starting":
        refreshed_stop = Future()
        client.call_async.side_effect = [refreshed_stop]
        complete(started)
        complete(stopped)  # Earlier stop response does not cover the late start.
        assert not coordinator.recording_stopped
        stopped = refreshed_stop
    complete(stopped)

    saved = stored(repository)
    assert saved.completion_state is (
        MeasurementCompletionState.FAILED if phase == "failed"
        else MeasurementCompletionState.CANCELLED
    )
    assert saved.sample_counts["magnetic_field"] == (0 if phase == "starting" else 1)
    assert coordinator.recording_stopped


@pytest.mark.parametrize("ros_nanoseconds", [START_NS, 0, START_NS * 2])
@pytest.mark.parametrize("phase", ["startup", "stop"])
def test_acquisition_timeouts_use_monotonic_time_and_retain_failed_metadata(
    tmp_path, monkeypatch, ros_nanoseconds, phase,
):
    from rclpy.clock import ClockType
    from fault_detector_spot.application.coordinators import sensor_acquisition_coordinator as module

    now = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    coordinator, repository, node, client, started, stopped = make_coordinator(tmp_path)
    assert node.create_timer.call_args.kwargs["clock"].clock_type == ClockType.STEADY_TIME
    coordinator.start(request())
    if phase == "startup":
        complete(started)
    else:
        coordinator.stop(cancelled=True)
    node.get_clock.return_value.now.return_value.nanoseconds = ros_nanoseconds
    now[0] += coordinator.START_TIMEOUT_SEC if phase == "startup" else coordinator.STOP_TIMEOUT_SEC
    coordinator._tick()
    if phase == "startup":
        assert coordinator.snapshot().status is SensorAcquisitionStatus.STOPPING
        assert not coordinator.recording_stopped
        assert [call.args[0].enabled for call in client.call_async.call_args_list] == [True, False]
        complete(stopped)

    assert coordinator.recording_stopped is (phase == "startup")
    assert coordinator.snapshot().status is SensorAcquisitionStatus.FAILED
    assert "Timed out" in coordinator.snapshot().detail
    saved = stored(repository)
    assert saved.completion_state is MeasurementCompletionState.FAILED
    if phase == "stop":
        with pytest.raises(RuntimeError, match="stop is unconfirmed"):
            coordinator.start(request())


@pytest.mark.parametrize("with_geometry", [False, True])
def test_recordings_reuse_resources_and_ignore_late_callbacks(tmp_path, monkeypatch, with_geometry):
    from fault_detector_spot.inspection.model.sensor_models import SensorChannelSource

    coordinator, repository, node, client, _, _ = make_coordinator(tmp_path)
    timer = node.create_timer.return_value
    tick = node.create_timer.call_args.args[1]
    listener, buffer_factory = MagicMock(), MagicMock()
    listener_factory = MagicMock(return_value=listener)
    module = 'fault_detector_spot.application.coordinators.sensor_acquisition_coordinator.tf2_ros'
    monkeypatch.setattr(module + '.Buffer', buffer_factory)
    monkeypatch.setattr(module + '.TransformListener', listener_factory)
    if with_geometry:
        coordinator.sensors.load.return_value = replace(definition(), channels=definition().channels + (
            SensorChannel(channel_id='geometry', topic='', message_type='',
                          source_kind=SensorChannelSource.SPOT_GEOMETRY),
        ))

    for attempt in range(3):
        started, stopped = Future(), Future()
        client.call_async.side_effect = [started, stopped]
        coordinator.start(request())
        complete(started)
        receive = topic_callback(node)
        if attempt:  # Also exercise a stop before the first physical sample.
            receive(magnetic_sample())
            assert coordinator.snapshot().status is SensorAcquisitionStatus.RECORDING
        coordinator.stop()
        complete(stopped)
        timer.cancel.assert_called()
        # ROS may already have queued these callbacks when finalization finishes.
        receive(magnetic_sample())
        tick()
        assert coordinator.snapshot().status is SensorAcquisitionStatus.IDLE
        assert stored(repository, START_NS + attempt).sample_counts['magnetic_field'] == int(attempt > 0)

    assert node.create_subscription.call_count == 2
    assert node.create_client.call_count == 1
    assert listener_factory.call_count == buffer_factory.call_count == int(with_geometry)
    listener.unregister.assert_not_called()
    node.destroy_subscription.assert_not_called()
    node.destroy_client.assert_not_called()
    node.destroy_timer.assert_not_called()

    client.call_async.side_effect = [Future(), Future()]
    coordinator.start(request())
    assert node.create_timer.call_count == 1
    assert timer.reset.call_count == 4
    coordinator.request_shutdown()
    coordinator.close(stop_unconfirmed=True)
    tick()
    node.destroy_timer.assert_not_called()


def test_shutdown_waits_for_delayed_start_and_a_fresh_stop_reply(tmp_path):
    coordinator, _, node, client, started, stopped = make_coordinator(tmp_path)
    refreshed = Future()
    client.call_async.side_effect = [started, stopped, refreshed]
    coordinator.start(request())
    coordinator.request_shutdown()
    complete(stopped)
    assert not coordinator.shutdown_status()[0]
    node.destroy_client.assert_not_called()
    node.destroy_subscription.assert_not_called()
    complete(started)
    assert not coordinator.shutdown_status()[0]
    complete(refreshed)
    assert coordinator.shutdown_status()[0]
    coordinator.close()
    assert [call.args[0].enabled for call in client.call_async.call_args_list] == [True, False, False]


@pytest.mark.parametrize("finalize_fails", [False, True])
def test_shutdown_close_retains_session_until_confirmation_or_successful_forced_cleanup(
    tmp_path, monkeypatch, finalize_fails,
):
    coordinator, repository, _, _, started, _ = make_coordinator(tmp_path)
    coordinator.start(request())
    complete(started)
    coordinator.request_shutdown()
    with pytest.raises(RuntimeError, match="confirmation"):
        coordinator.close()
    assert coordinator._session is not None
    if finalize_fails:
        with monkeypatch.context() as patch:
            patch.setattr(repository, "finalize", MagicMock(side_effect=OSError("disk unavailable")))
            with pytest.raises(OSError, match="disk unavailable"):
                coordinator.close(stop_unconfirmed=True)
        assert coordinator._session is not None
    coordinator.close(stop_unconfirmed=True)
    assert coordinator._session is None
    assert not coordinator.recording_stopped
    assert "stop-unconfirmed" in coordinator.snapshot().detail
    assert stored(repository).completion_state is MeasurementCompletionState.FAILED
    coordinator.close(stop_unconfirmed=True)


def test_recording_source_cleanup_error_does_not_block_head_stop_or_other_sources(tmp_path):
    coordinator, _, _, client, started, stopped = make_coordinator(tmp_path)
    coordinator.start(request())
    complete(started)
    source = MagicMock()
    other = MagicMock()
    source.stop.side_effect = [RuntimeError('source busy'), RuntimeError('source busy'), None]
    coordinator._session.sources = [source, other]
    coordinator.request_shutdown()
    assert not client.call_async.call_args.args[0].enabled
    other.stop.assert_called_once()
    with pytest.warns(UserWarning, match="Unhandled exception in done callback:.*source busy"):
        complete(stopped)
    assert coordinator._session is not None
    coordinator.close(stop_unconfirmed=True)
    assert coordinator._session is None
    assert source.stop.call_count == 3
    other.stop.assert_called_once()


def test_normal_finalization_failure_remains_owned_until_shutdown_retry(tmp_path, monkeypatch):
    from fault_detector_spot.shared.persistence import file_storage

    coordinator, repository, _, _, started, stopped = make_coordinator(tmp_path)
    coordinator.start(request())
    complete(started)
    active = coordinator._session.recording
    path = repository.get_metadata_path(active)
    original = path.read_bytes()

    def fail_replace(*_args):
        raise OSError('disk unavailable')

    coordinator.stop()
    with monkeypatch.context() as patch:
        patch.setattr(file_storage.os, 'replace', fail_replace)
        with pytest.warns(UserWarning, match="Unhandled exception in done callback:.*disk unavailable"):
            complete(stopped)
    assert coordinator._session is not None
    assert repository.is_open(active)
    assert path.read_bytes() == original
    assert coordinator.snapshot().status is SensorAcquisitionStatus.FAILED

    coordinator.request_shutdown()
    assert coordinator.shutdown_status()[0]
    coordinator.close()
    assert not repository.is_open(active)
    assert stored(repository).completion_state is MeasurementCompletionState.FAILED
