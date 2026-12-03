import pytest

from builtin_interfaces.msg import Time as TimeMessage
from rclpy.time import Time

from fault_detector_spot.sensing.observations.tag_observation_time import (
    is_observation_fresh,
    observation_age_sec,
)


def make_stamp(seconds: float) -> TimeMessage:
    whole_seconds = int(seconds)
    nanoseconds = int(
        (seconds - whole_seconds) * 1_000_000_000
    )
    return TimeMessage(
        sec=whole_seconds,
        nanosec=nanoseconds,
    )


def test_observation_age():
    current = Time(seconds=10.0)
    stamp = make_stamp(9.8)

    age = observation_age_sec(current, stamp)

    assert abs(age - 0.2) < 1e-9


@pytest.mark.parametrize("stamp_seconds, accepted", [
    (9.8, True),
    (9.0, False),
    (10.2, False),
    (0.0, False),
], ids=["fresh", "stale", "future", "unstamped"])
def test_freshness_requires_a_recent_real_observation(stamp_seconds, accepted):
    assert is_observation_fresh(
        Time(seconds=10.0), make_stamp(stamp_seconds), maximum_age_sec=0.5,
    ) is accepted
