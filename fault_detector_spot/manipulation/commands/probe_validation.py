"""Shared input checks for probe execution commands."""

import math


def require_motion_sensor_id(motion_sensor_id: str, operation: str) -> str:
    sensor_id = str(motion_sensor_id).strip()
    if not sensor_id:
        raise ValueError(f"{operation} requires active sensor geometry")
    return sensor_id


def validate_expected_distance(expected_distance_m: float | None) -> float | None:
    expected = None if expected_distance_m is None else float(expected_distance_m)
    if expected is not None and (not math.isfinite(expected) or expected <= 0.0):
        raise ValueError("Expected sensor tip distance must be positive")
    return expected
