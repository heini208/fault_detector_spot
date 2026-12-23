"""Focused tests for recording-only ROS and Spot geometry sources."""

from dataclasses import replace
import json
from types import SimpleNamespace

import pytest
from rclpy.time import Time
from sensor_msgs.msg import Temperature
from std_msgs.msg import Float64

from fault_detector_spot.inspection.measurement import (
    MeasurementCompletionState,
    MeasurementRecording,
    MeasurementRepository,
)
from fault_detector_spot.inspection.measurement.ros_topic_recording_source import (
    RosTopicRecordingSource,
)
from fault_detector_spot.inspection.measurement.spot_geometry_recording_source import (
    SpotGeometryRecordingSource,
)
from fault_detector_spot.shared.geometry.models import (
    PoseData,
    QuaternionData,
    Vector3Data,
)
from fault_detector_spot.inspection.model.sensor_models import (
    SensorChannel,
    SensorChannelSource,
)


class _Node:
    def __init__(self, nanoseconds=7_000_000_011):
        self.nanoseconds = nanoseconds
        self.clock = SimpleNamespace(now=lambda: Time(nanoseconds=self.nanoseconds))
        self.subscription = None
        self.subscription_callback = None
        self.timer = None
        self.timer_callback = None
        self.destroyed = []

    def get_clock(self):
        return self.clock

    def create_subscription(self, message_type, topic, callback, qos):
        self.subscription = (message_type, topic, qos)
        self.subscription_callback = callback
        return self.subscription

    def destroy_subscription(self, subscription):
        self.destroyed.append(subscription)

    def create_timer(self, period, callback):
        self.timer = (period, callback)
        self.timer_callback = callback
        return self.timer

    def destroy_timer(self, timer):
        self.destroyed.append(timer)


def _pose(x, y=0.0, z=0.0):
    return PoseData(
        position=Vector3Data(x=x, y=y, z=z),
        orientation=QuaternionData.identity(),
    )


def _recording(channel, started_at_ns=1_788_371_731_438_271_923):
    return MeasurementRecording.start(
        object_id="motor_01",
        routine_id="magnetic_scan",
        probe_point_id="bearing_front",
        sensor_id="bmm150_probe",
        attachment_revision=4,
        started_at_ns=started_at_ns,
        configured_channels=(channel,),
    )


def test_ros_topic_source_subscribes_only_while_recording(tmp_path):
    channel = SensorChannel(
        channel_id="temperature", topic="/sensors/probe/temperature",
        message_type="sensor_msgs/msg/Temperature",
    )
    recording = _recording(channel)
    repository = MeasurementRepository(tmp_path)
    repository.create(recording)
    node = _Node()
    first_samples = []
    source = RosTopicRecordingSource(
        node=node,
        repository=repository,
        recording=recording,
        channel=channel,
        on_first_sample=lambda channel_id, timestamp: first_samples.append(
            (channel_id, timestamp)
        ),
    )
    assert node.subscription is None
    source.start()
    assert node.subscription[0:2] == (Temperature, "/sensors/probe/temperature")
    message = Temperature(temperature=4.5)
    message.header.stamp.sec, message.header.stamp.nanosec = 5, 23

    node.subscription_callback(message)
    node.subscription_callback(message)
    source.stop()
    node.subscription_callback(message)
    finalized = repository.finalize(
        recording,
        MeasurementCompletionState.COMPLETE,
        recording.started_at_ns + 1,
    )

    rows = [
        json.loads(line)
        for line in repository.get_channel_path(
            recording,
            channel.channel_id,
        ).read_text(encoding="utf-8").splitlines()
    ]
    assert rows == [{
        "receive_time_ns": 7_000_000_011,
        "source_time_ns": 5_000_000_023,
        "data": {
            "header": {"stamp": {"sec": 5, "nanosec": 23}, "frame_id": ""},
            "temperature": 4.5, "variance": 0.0,
        },
    }] * 2
    assert first_samples == [("temperature", 7_000_000_011)]
    assert finalized.sample_counts == {"temperature": 2}
    assert node.destroyed == [node.subscription]


@pytest.mark.parametrize("stamp_offset,receipt_offset,accepted", [
    pytest.param(-1, 10, False, id="before-activation"),
    pytest.param(0, 10, True, id="activation-boundary"),
    pytest.param(5, 10, True, id="inside-window"),
    pytest.param(10, 10, True, id="receipt-boundary"),
    pytest.param(11, 10, False, id="future"),
    pytest.param(0, -1, False, id="active-clock-rewind"),
    pytest.param("zero", 10, False, id="unsynchronized"),
    pytest.param("missing", 10, False, id="headerless"),
    pytest.param("invalid", 10, False, id="negative-stamp"),
])
def test_physical_samples_require_current_capture_time_not_storage_identity(
    tmp_path, stamp_offset, receipt_offset, accepted,
):
    node = _Node(nanoseconds=10_000_000_000)
    message_type = "std_msgs/msg/Float64" if stamp_offset == "missing" else "sensor_msgs/msg/Temperature"
    channel = SensorChannel("field", "/sensors/bmm150_probe/field", message_type)
    # Storage identity can be ahead of ROS time after repeated starts or a rewind.
    recording = _recording(channel, started_at_ns=node.nanoseconds + 100)
    repository = MeasurementRepository(tmp_path)
    repository.create(recording)
    first_samples = []
    source = RosTopicRecordingSource(
        node=node, repository=repository, recording=recording, channel=channel,
        require_current_sample=True, on_first_sample=lambda *_args: first_samples.append(True),
    )
    source.start()
    message = Temperature(temperature=4.5)
    if isinstance(stamp_offset, int):
        message.header.stamp = Time(nanoseconds=node.nanoseconds + stamp_offset).to_msg()
    elif stamp_offset == "missing":
        message = Float64(data=4.5)
    elif stamp_offset == "invalid":
        message.header.stamp.sec = -1
    node.nanoseconds += receipt_offset
    node.subscription_callback(message)
    source.stop()
    saved = repository.finalize(recording, MeasurementCompletionState.COMPLETE, recording.started_at_ns)

    assert first_samples == ([True] if accepted else [])
    assert saved.sample_counts == {"field": int(accepted)}
    rows = repository.get_channel_path(saved, "field").read_text().splitlines()
    assert len(rows) == int(accepted)
    if rows:
        assert json.loads(rows[0])["source_time_ns"] == 10_000_000_000 + stamp_offset


@pytest.mark.parametrize("externally_sampled", [False, True])
@pytest.mark.parametrize("manual", [True, False])
def test_geometry_source_records_poses_and_deduplicates_tf_errors(tmp_path, externally_sampled, manual):
    channel = SensorChannel(
        channel_id="spot_geometry",
        topic="",
        message_type="",
        source_kind=SensorChannelSource.SPOT_GEOMETRY,
    )
    recording = _recording(
        channel,
        started_at_ns=1_788_371_731_438_271_924,
    )
    if manual:
        recording = replace(recording, object_id="", routine_id="", probe_point_id="")
    repository = MeasurementRepository(tmp_path)
    repository.create(recording)
    node = _Node(nanoseconds=8_000_000_019)
    first_samples = []
    errors = []
    lookup_attempts = {"count": 0}

    def lookup(_buffer, target, source, timeout_sec):
        assert target == "odom"
        assert timeout_sec == 0.02
        if lookup_attempts["count"] < 2:
            lookup_attempts["count"] += 1
            raise LookupError("TF is warming up")
        return {
            "body": _pose(1.0),
            "hand": _pose(2.0),
            "bmm150_probe_probe": _pose(12.0),
        }[source]

    source = SpotGeometryRecordingSource(
        node=node,
        tf_buffer=object(),
        repository=repository,
        recording=recording,
        channel=channel,
        object_pose_execution=None if manual else _pose(10.0),
        probe_frame="bmm150_probe_probe",
        on_first_sample=lambda channel_id, timestamp: first_samples.append(
            (channel_id, timestamp)
        ),
        on_error=lambda channel_id, exception: errors.append(
            (channel_id, str(exception))
        ),
        pose_lookup=lookup,
        externally_sampled=externally_sampled,
    )
    source.start()
    if externally_sampled:
        assert node.timer is None
        sample = source.sample
    else:
        assert node.timer[0] == 0.1
        sample = node.timer_callback
    sample()
    sample()
    sample()
    source.stop()
    finalized = repository.finalize(
        recording,
        MeasurementCompletionState.COMPLETE,
        recording.started_at_ns + 1,
    )

    row = json.loads(
        repository.get_channel_path(
            recording,
            channel.channel_id,
        ).read_text(encoding="utf-8")
    )
    assert row["source_time_ns"] == 8_000_000_019
    assert row["data"]["frames"] == {
        "execution": "odom",
        "body": "body",
        "hand": "hand",
        "probe": "bmm150_probe_probe",
        "object": "" if manual else "motor_01",
    }
    assert row["data"]["probe_pose_execution"]["position"]["x"] == 12.0
    if manual:
        assert row["data"]["object_pose_execution"] is None
        assert row["data"]["probe_pose_object"] is None
        assert row["data"]["body_pose_execution"] and row["data"]["hand_pose_execution"]
    else:
        assert row["data"]["object_pose_execution"]["position"]["x"] == 10.0
        assert row["data"]["probe_pose_object"]["position"]["x"] == 2.0
    assert errors == [("spot_geometry", "TF is warming up")]
    assert first_samples == [("spot_geometry", 8_000_000_019)]
    assert finalized.sample_counts == {"spot_geometry": 1}
    assert node.destroyed == ([] if externally_sampled else [node.timer])
    sample()  # A queued callback after stop must not append another sample.
    assert errors == [("spot_geometry", "TF is warming up")]
