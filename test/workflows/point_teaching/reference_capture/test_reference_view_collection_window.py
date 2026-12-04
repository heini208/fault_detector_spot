"""Tests for time-bounded raw camera collection."""

from unittest.mock import Mock

import pytest
from sensor_msgs.msg import Image
from sensing_test_support import pinhole_camera_info

from fault_detector_spot.inspection.setup import (
    reference_view_input_synchronizer as synchronizer_module,
)


ReferenceViewInputSynchronizer = (
    synchronizer_module.ReferenceViewInputSynchronizer
)


def make_camera_info():
    return pinhole_camera_info(
        1, 1, fx=1.0, fy=1.0, cx=0.0, cy=0.0,
        frame_id="hand_color_image_sensor",
    )


def make_synchronizer():
    synchronizer = ReferenceViewInputSynchronizer(
        node=Mock(spec=["create_subscription"]),
        rgb_topic="/camera/hand/image",
        depth_topic="/depth_registered/hand/image",
        rgb_camera_info_topic="/camera/hand/camera_info",
        depth_camera_info_topic="/depth_registered/hand/camera_info",
        maximum_timestamp_skew_sec=0.05,
        collection_duration_sec=1.0,
    )
    synchronizer._rgb_camera_info_callback(make_camera_info())
    synchronizer._depth_camera_info_callback(make_camera_info())
    return synchronizer


def make_image(nanosec):
    image = Image()
    image.header.frame_id = "hand_color_image_sensor"
    image.header.stamp.sec = 10
    image.header.stamp.nanosec = nanosec
    return image


@pytest.fixture
def clock(monkeypatch):
    value = [1_000_000_000]
    monkeypatch.setattr(synchronizer_module.time, "monotonic_ns", lambda: value[0])
    return value


@pytest.fixture(params=[False, True], ids=["pair", "anchored"])
def read_snapshot(request):
    def read(synchronizer, minimum_input_sequence):
        if request.param:
            return synchronizer.best_snapshot_with_timestamp_anchor(
                minimum_input_sequence, (10_505_000_000,),
            )
        return synchronizer.best_snapshot(minimum_input_sequence)
    return read


def test_collection_waits_one_second_then_selects_best_pair(
    clock, read_snapshot,
):
    synchronizer = make_synchronizer()
    synchronizer.begin_collection(1)
    synchronizer._rgb_callback(make_image(100_000_000))
    synchronizer._depth_callback(make_image(110_000_000))
    synchronizer._rgb_callback(make_image(500_000_000))
    synchronizer._depth_callback(make_image(505_000_000))

    assert synchronizer.collection_ready() is False
    with pytest.raises(RuntimeError, match="not complete"):
        read_snapshot(synchronizer, 1)

    clock[0] += 1_000_000_000
    with pytest.raises(RuntimeError, match="does not match"):
        read_snapshot(synchronizer, 2)
    snapshot = read_snapshot(synchronizer, 1)

    assert snapshot[0].header.stamp.nanosec == 500_000_000
    assert snapshot[1].header.stamp.nanosec == 505_000_000


def test_active_collection_retains_every_frame_in_window(clock):
    synchronizer = make_synchronizer()
    synchronizer.begin_collection(1)

    for index in range(80):
        stamp = 100_000_000 + index * 1_000_000
        synchronizer._rgb_callback(make_image(stamp))
        synchronizer._depth_callback(make_image(stamp + 100_000))

    assert synchronizer._collection.rgb_images.maxlen is None
    assert synchronizer._collection.depth_images.maxlen is None
    assert len(synchronizer._collection.rgb_images) == 80
    assert len(synchronizer._collection.depth_images) == 80


def test_collection_excludes_inputs_before_minimum_sequence(
    clock,
):
    synchronizer = make_synchronizer()
    synchronizer._rgb_callback(make_image(100_000_000))
    synchronizer._depth_callback(make_image(105_000_000))
    synchronizer.begin_collection(3)
    synchronizer._rgb_callback(make_image(500_000_000))
    synchronizer._depth_callback(make_image(510_000_000))

    clock[0] += 1_000_000_000
    snapshot = synchronizer.best_snapshot(3)

    assert snapshot[0].header.stamp.nanosec == 500_000_000


def test_collection_freezes_after_window_end(clock):
    synchronizer = make_synchronizer()
    synchronizer.begin_collection(1)
    synchronizer._rgb_callback(make_image(100_000_000))
    synchronizer._depth_callback(make_image(105_000_000))

    clock[0] += 1_100_000_000
    synchronizer._rgb_callback(make_image(800_000_000))
    synchronizer._depth_callback(make_image(805_000_000))
    snapshot = synchronizer.best_snapshot(1)

    assert snapshot[0].header.stamp.nanosec == 100_000_000


def test_collection_freezes_both_calibrations_at_start(clock, read_snapshot):
    synchronizer = make_synchronizer()
    synchronizer._rgb_camera_info.k[0] = 100.0
    synchronizer._depth_camera_info.k[0] = 200.0
    synchronizer.begin_collection(1)

    newer_rgb_info = make_camera_info()
    newer_depth_info = make_camera_info()
    newer_rgb_info.k[0] = 300.0
    newer_depth_info.k[0] = 400.0
    synchronizer._rgb_camera_info_callback(newer_rgb_info)
    synchronizer._depth_camera_info_callback(newer_depth_info)
    synchronizer._rgb_callback(make_image(100_000_000))
    synchronizer._depth_callback(make_image(105_000_000))

    clock[0] += 1_000_000_000
    snapshot = read_snapshot(synchronizer, 1)

    assert snapshot[2].k[0] == 100.0
    assert snapshot[3].k[0] == 200.0

    for message in snapshot[:4]:
        message.header.frame_id = "changed by caller"
    snapshot[2].k[0] = 900.0
    snapshot[3].k[0] = 900.0
    repeated = read_snapshot(synchronizer, 1)
    assert all(
        message.header.frame_id == "hand_color_image_sensor"
        for message in repeated[:4]
    )
    assert repeated[2].k[0] == 100.0
    assert repeated[3].k[0] == 200.0


def test_waiting_collection_keeps_buffered_pair_and_prunes_stale(clock):
    synchronizer = make_synchronizer()
    synchronizer._rgb_callback(make_image(100_000_000))
    synchronizer._depth_callback(make_image(105_000_000))
    synchronizer.begin_collection(0, timeout_sec=3.0)
    assert synchronizer.fresh_pair_ready(11_000_000_000, 1.5)
    assert not synchronizer.fresh_pair_ready(12_000_000_000, 1.5)


def test_waiting_collection_accepts_delayed_pair_and_retains_it_on_retry(clock):
    synchronizer = make_synchronizer()
    synchronizer.begin_collection(0, timeout_sec=3.0)
    clock[0] += 2_000_000_000
    assert not synchronizer.fresh_pair_ready(11_000_000_000, 1.5)
    synchronizer._rgb_callback(make_image(100_000_000))
    synchronizer._depth_callback(make_image(105_000_000))
    assert synchronizer.fresh_pair_ready(11_000_000_000, 1.5)
    synchronizer.finish_collection()
    assert synchronizer.best_snapshot(0) is not None
    synchronizer.cancel_collection()
    synchronizer.begin_collection(0, timeout_sec=3.0)
    assert synchronizer.fresh_pair_ready(11_000_000_000, 1.5)
    synchronizer.finish_collection()
    assert synchronizer.best_snapshot(0) is not None
