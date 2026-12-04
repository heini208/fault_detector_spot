"""Tests for raw reference-view input collection."""

import math

import pytest
from sensor_msgs.msg import CameraInfo, Image
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data

from fault_detector_spot.inspection.setup.reference_view_input_synchronizer import (
    ReferenceViewInputSynchronizer,
)


class FakeSubscription:
    """Provide a weak-referenceable subscription for real callback groups."""

    def __init__(self, **attributes):
        self.__dict__.update(attributes)


class FakeNode:
    """Record direct ROS subscriptions."""

    def __init__(self):
        self.subscriptions = []
        self.default_callback_group = MutuallyExclusiveCallbackGroup()

    def create_subscription(
        self,
        message_type,
        topic,
        callback,
        qos_profile,
        *,
        callback_group=None,
    ):
        group = callback_group or self.default_callback_group
        subscription = FakeSubscription(
            message_type=message_type,
            topic=topic,
            callback=callback,
            qos_profile=qos_profile,
            callback_group=group,
        )
        group.add_entity(subscription)
        self.subscriptions.append(subscription)
        return subscription


def make_synchronizer(
    image_skew=0.03,
    collection_duration=1.0,
):
    node = FakeNode()
    synchronizer = ReferenceViewInputSynchronizer(
        node=node,
        rgb_topic="/camera/hand/image",
        depth_topic="/depth_registered/hand/image",
        rgb_camera_info_topic="/camera/hand/camera_info",
        depth_camera_info_topic=(
            "/depth_registered/hand/camera_info"
        ),
        maximum_timestamp_skew_sec=image_skew,
        collection_duration_sec=collection_duration,
    )
    return synchronizer, node


def test_subscriptions_cover_both_images_and_calibrations_with_suitable_qos():
    synchronizer, node = make_synchronizer()

    assert [subscription.topic for subscription in node.subscriptions] == [
        "/camera/hand/image",
        "/depth_registered/hand/image",
        "/camera/hand/camera_info",
        "/depth_registered/hand/camera_info",
    ]
    assert synchronizer.rgb_subscription is node.subscriptions[0]
    assert synchronizer.depth_subscription is node.subscriptions[1]

    rgb_qos = synchronizer.rgb_subscription.qos_profile
    assert rgb_qos.reliability == ReliabilityPolicy.RELIABLE
    assert rgb_qos.durability == DurabilityPolicy.VOLATILE
    for subscription in node.subscriptions[1:]:
        assert subscription.qos_profile == qos_profile_sensor_data


def test_camera_callbacks_are_independent_of_default_group_and_other_cameras():
    first, node = make_synchronizer()
    second = ReferenceViewInputSynchronizer(
        node, "/other/rgb", "/other/depth", "/other/rgb_info", "/other/depth_info",
    )
    unrelated = node.create_subscription(object, "/unrelated", lambda _: None, 10)
    default_group = unrelated.callback_group
    first_group = first.rgb_subscription.callback_group
    second_group = second.rgb_subscription.callback_group

    assert default_group.beginning_execution(unrelated)
    try:
        assert first_group.beginning_execution(first.depth_subscription)
        try:
            # A busy camera still serializes its own callbacks, but does not
            # prevent a different camera from collecting its RGB frame.
            assert not first_group.can_execute(first.rgb_subscription)
            assert second_group.beginning_execution(second.rgb_subscription)
            second_group.ending_execution(second.rgb_subscription)
        finally:
            first_group.ending_execution(first.depth_subscription)
        assert first_group.can_execute(first.rgb_subscription)
    finally:
        default_group.ending_execution(unrelated)


def test_collection_requires_begin_rejects_overlap_and_can_restart_after_cancel():
    synchronizer, _ = make_synchronizer()
    with pytest.raises(RuntimeError, match="No reference-view"):
        synchronizer.best_snapshot_with_timestamp_anchor(1, (10_105_000_000,))
    synchronizer.begin_collection(1)
    assert synchronizer.collection_active
    with pytest.raises(RuntimeError, match="already active"):
        synchronizer.begin_collection(1)
    diagnostics = synchronizer.collection_diagnostics(1)
    assert "rgb_frames=0" in diagnostics
    assert "depth_frames=0" in diagnostics
    assert "valid_pair=no" in diagnostics
    synchronizer.cancel_collection()
    assert not synchronizer.collection_active
    synchronizer.begin_collection(1)
    assert synchronizer.collection_active


@pytest.mark.parametrize("missing_topic", range(4), ids=["rgb", "depth", "rgb-info", "depth-info"])
def test_collection_readiness_requires_each_image_and_calibration(missing_topic):
    synchronizer, node = make_synchronizer()
    messages = [Image(), Image(), CameraInfo(), CameraInfo()]
    for index, (subscription, message) in enumerate(zip(node.subscriptions, messages)):
        if index != missing_topic:
            subscription.callback(message)
    assert not synchronizer.ready_for_collection()
    node.subscriptions[missing_topic].callback(messages[missing_topic])
    assert synchronizer.ready_for_collection()


@pytest.mark.parametrize(
    "image_skew,duration,message",
    [
        (-0.01, 1.0, "timestamp skew"),
        (0.05, 0.0, "Collection duration"),
        (math.inf, 1.0, "timestamp skew"),
    ],
)
def test_invalid_configuration_is_rejected(
    image_skew,
    duration,
    message,
):
    with pytest.raises(ValueError, match=message):
        make_synchronizer(
            image_skew=image_skew,
            collection_duration=duration,
        )


def test_invalid_collection_request_is_rejected():
    synchronizer, _ = make_synchronizer()

    with pytest.raises(ValueError, match="input sequence"):
        synchronizer.begin_collection(-1)
