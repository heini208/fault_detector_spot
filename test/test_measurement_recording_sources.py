"""Focused tests for recording-only ROS and Spot geometry sources."""

import json
from types import SimpleNamespace

import pytest
from rclpy.time import Time
from sensor_msgs.msg import Temperature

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
        self.clock = SimpleNamespace(now=lambda: Time(nanoseconds=nanoseconds))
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


@pytest.mark.parametrize("externally_sampled", [False, True])
def test_geometry_source_records_poses_and_deduplicates_tf_errors(tmp_path, externally_sampled):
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
        object_pose_execution=_pose(10.0),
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
        "object": "motor_01",
    }
    assert row["data"]["object_pose_execution"]["position"]["x"] == 10.0
    assert row["data"]["probe_pose_execution"]["position"]["x"] == 12.0
    assert row["data"]["probe_pose_object"]["position"]["x"] == 2.0
    assert errors == [("spot_geometry", "TF is warming up")]
    assert first_samples == [("spot_geometry", 8_000_000_019)]
    assert finalized.sample_counts == {"spot_geometry": 1}
    assert node.destroyed == ([] if externally_sampled else [node.timer])
    sample()  # A queued callback after stop must not append another sample.
    assert errors == [("spot_geometry", "TF is warming up")]
