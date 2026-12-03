"""Tests for per-tag observation caching."""

from fault_detector_msgs.msg import TagElement
from rclpy.time import Time

from fault_detector_spot.sensing.observations import (
    tag_observation_cache,
)

TagObservationCache = tag_observation_cache.TagObservationCache


def make_tag(
    tag_id: int,
    stamp_sec: int,
    x: float,
) -> TagElement:
    """Create a timestamped body-frame tag observation."""
    tag = TagElement()
    tag.id = tag_id
    tag.pose.header.frame_id = "body"
    tag.pose.header.stamp.sec = stamp_sec
    tag.pose.pose.position.x = x
    tag.pose.pose.orientation.w = 1.0
    return tag


def test_cache_retains_newest_observation_through_missed_frames_until_expiry():
    cache = TagObservationCache(max_age_sec=2.0)
    cache.update({7: make_tag(7, 10, 2.0)})
    cache.update({7: make_tag(7, 9, 1.0)})
    cache.update({})

    snapshot = cache.snapshot(Time(seconds=10.5))

    assert set(snapshot) == {7}
    assert snapshot[7].pose.pose.position.x == 2.0
    snapshot[7].pose.pose.position.x = 99.0
    assert cache.snapshot(Time(seconds=10.5))[7].pose.pose.position.x == 2.0
    assert cache.snapshot(Time(seconds=12.1)) == {}
