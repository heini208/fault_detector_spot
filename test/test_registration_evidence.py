"""Readable evidence table: map matching, refinement, and permission to recover."""

from types import SimpleNamespace

import pytest
from rtabmap_msgs.msg import Info

from fault_detector_spot.navigation.localization_quality import (
    accepted_lidar_localization,
    accepted_localization,
    lidar_localization_result,
)


REJECTION = "Loop/RejectedHypothesis/"
GLOBAL_ICP = "Proximity/Space_detections_added_icp_global/"
MULTI_ICP = "Proximity/Space_detections_added_icp_multi/"
SINGLE_NODE = "Proximity/Space_detections_added_visually/"


def registration(*, loop=0, proximity=456, rejection=0.0, global_icp=1.0, multi_icp=0.0):
    return Info(
        loop_closure_id=loop, proximity_detection_id=proximity,
        stats_keys=[REJECTION, GLOBAL_ICP, MULTI_ICP],
        stats_values=[rejection, global_icp, multi_icp],
    )


def assert_evidence(info, *, map_match=False, lidar_match=False, result=None):
    assert accepted_localization(info) is map_match
    assert accepted_lidar_localization(info) is lidar_match
    # Unknown evidence must not become an explicit failure that permits recovery.
    assert lidar_localization_result(info) is result


@pytest.mark.parametrize("fields,map_match,lidar_match,result", [
    pytest.param({}, True, True, True, id="global-icp"),
    pytest.param({"global_icp": 0.0, "multi_icp": 1.0}, True, True, True, id="multi-icp"),
    pytest.param({"multi_icp": 3.0}, True, True, True, id="both-icp-paths"),
    pytest.param({"loop": 123, "proximity": 0}, True, False, None, id="icp-needs-proximity"),
    pytest.param({"global_icp": 0.0}, True, False, None, id="unproven-lidar"),
    pytest.param({"loop": 123, "proximity": 0, "global_icp": 0.0}, True, False, None, id="visual-loop"),
    pytest.param({"proximity": 0, "global_icp": 0.0}, False, False, False, id="no-match"),
    pytest.param({"rejection": 1.0}, False, False, False, id="rejected-positive-icp"),
    pytest.param({"rejection": 1.0, "proximity": 0}, False, False, False, id="rejected-without-match"),
])
def test_registration_outcomes(fields, map_match, lidar_match, result):
    assert_evidence(registration(**fields), map_match=map_match, lidar_match=lidar_match, result=result)


def test_scan_to_scan_odometry_is_not_a_lidar_map_match():
    info = registration(global_icp=0.0)
    info.stats_keys.append("NeighborLinkRefining/ICP_inliers_ratio/")
    info.stats_values.append(1.0)
    assert_evidence(info, map_match=True)


@pytest.mark.parametrize("index", [0, 1, 2], ids=["rejection", "global-icp", "multi-icp"])
@pytest.mark.parametrize("fault", ["missing", "duplicate", "wrong-key"])
def test_each_exact_statistic_is_required_once(index, fault):
    info = registration(multi_icp=1.0)
    if fault == "missing":
        del info.stats_keys[index]
        del info.stats_values[index]
    elif fault == "duplicate":
        info.stats_keys.append(info.stats_keys[index])
        info.stats_values.append(1.0)
    else:
        info.stats_keys[index] = info.stats_keys[index].rstrip("/")
    assert_evidence(info, map_match=index != 0)


@pytest.mark.parametrize("index", [0, 1, 2])
@pytest.mark.parametrize("value", [-1.0, float("nan"), float("inf"), None, True, "1.0", "invalid"])
def test_invalid_statistic_cannot_be_masked_by_another_positive_counter(index, value):
    original = registration(multi_icp=1.0)
    # Generated ROS messages disallow non-numeric fields; emulate corrupt input.
    info = SimpleNamespace(
        loop_closure_id=original.loop_closure_id,
        proximity_detection_id=original.proximity_detection_id,
        stats_keys=list(original.stats_keys), stats_values=list(original.stats_values),
    )
    info.stats_values[index] = value
    assert_evidence(info, map_match=index != 0)


@pytest.mark.parametrize("field", ["loop_closure_id", "proximity_detection_id"])
@pytest.mark.parametrize("value", [-1, 1.5, True, None])
def test_invalid_registration_identifier_is_unknown(field, value):
    info = SimpleNamespace(loop_closure_id=0, proximity_detection_id=456)
    original = registration()
    info.stats_keys, info.stats_values = original.stats_keys, original.stats_values
    setattr(info, field, value)
    assert_evidence(info)


@pytest.mark.parametrize("fault", ["absent", "no-fields", "unequal-lengths", "no-statistics", "invalid-rejection"])
def test_incomplete_registration_is_unknown(fault):
    info = registration()
    if fault == "absent":
        info = None
    elif fault == "no-fields":
        info = SimpleNamespace()
    elif fault == "unequal-lengths":
        info.stats_values.pop()
    elif fault == "no-statistics":
        info.stats_keys, info.stats_values = [], []
    else:
        info.stats_values[0] = 2.0
    assert_evidence(info)


@pytest.mark.parametrize("fault", ["missing", "invalid"])
def test_no_match_identifiers_do_not_turn_incomplete_evidence_into_failure(fault):
    info = registration(proximity=0, global_icp=0.0)
    if fault == "missing":
        info.stats_values.pop()
    else:
        info.stats_values[-1] = float("nan")
    assert_evidence(info)


@pytest.mark.parametrize("scan_only,counter,rejected,accepted", [
    (True, 1.0, False, True), (False, 1.0, False, False),
    (True, 1.0, True, False), (False, 1.0, True, False),
    (True, 0.0, False, False), (True, -1.0, False, False),
    (True, float("nan"), False, False), (True, float("inf"), False, False),
])
def test_single_node_match_requires_scan_only_runtime_valid_counter_and_acceptance(scan_only, counter, rejected, accepted):
    info = registration(global_icp=0.0, rejection=float(rejected))
    info.stats_keys.append(SINGLE_NODE)
    info.stats_values.append(counter)
    assert accepted_lidar_localization(info, scan_only_registration=scan_only) is accepted
