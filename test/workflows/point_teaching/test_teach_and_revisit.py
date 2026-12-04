"""One RGB-D point crosses authoring, disk storage and live revisit geometry.

ROS observations and physical completion are scripted; geometry, approval,
storage, command translation and target resolution use their real owners.
"""

from copy import deepcopy
from types import SimpleNamespace

import numpy as np
import pytest
from fault_detector_msgs.msg import OperationalIntent, TagElement, TagElementArray
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage

from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.application.coordinators.probe_setup_coordinator import ProbeSetupCoordinator
from fault_detector_spot.application.coordinators.setup_coordinator import SetupCoordinator
from fault_detector_spot.inspection.execution.saved_probe_motion import saved_probe_command
from fault_detector_spot.inspection.model.models import ImagePoint, ReferenceView
from fault_detector_spot.inspection.repository.multi_reference_view_repository import CapturedReferenceView, MultiReferenceViewRepository
from fault_detector_spot.inspection.repository.object_repository import ObjectRepository
from fault_detector_spot.inspection.setup.probe_setup_motion_state_source import ProbeSetupMotionStateSource
from fault_detector_spot.inspection.setup.probe_setup_motion import ProbeMotionKind, ProbeMotionRequest, ProbeSetupMotionCommandFactory
from fault_detector_spot.manipulation.arm_motion_speed import ArmMotionSpeedPolicy
from fault_detector_spot.manipulation.probe_motion_planner import ProbeMotionPlanner
from fault_detector_spot.shared.geometry.models import PoseData, QuaternionData, Vector3Data
from inspection_test_support import FakeSensorAttachmentController
from workflows.inspection_execution.test_saved_probe_motion_live_geometry import position, quaternion
from workflows.point_teaching.geometry.test_reference_candidate_surface_accuracy import capture_with_surface
from workflows.point_teaching.geometry.test_reference_view_rgb_depth_mapping import make_depth
from workflows.point_teaching.test_pre_approach_path_transport import executable_path
from workflows.point_teaching.test_probe_setup_coordinator import FakeCommandController


def pose_at(xyz, rotation):
    return PoseData(Vector3Data(*map(float, xyz)), QuaternionData(*map(float, rotation.as_quat())))


def assert_pose(actual, xyz, rotation):
    assert np.asarray(position(actual)) == pytest.approx(np.asarray(xyz), abs=1e-6)
    # Matrices also accept the equivalent quaternion with opposite signs.
    assert Rotation.from_quat(quaternion(actual)).as_matrix() == pytest.approx(
        rotation.as_matrix(), abs=1e-6,
    )


class SensorBus:
    """Deliver synthetic observations through real ROS subscription callbacks."""

    def __init__(self):
        self.subscriptions = {}
        self.seconds = 10.

    def create_subscription(self, _type, topic, callback, _qos, **_kwargs):
        self.subscriptions[topic] = callback
        return topic

    def destroy_subscription(self, topic):
        self.subscriptions.pop(topic, None)

    def get_clock(self):
        return self

    def now(self):
        return Time(seconds=self.seconds)

    def transform(self, parent, child, xyz, rotation, *, static=False):
        message = TransformStamped()
        message.header.frame_id, message.child_frame_id = parent, child
        message.header.stamp = self.now().to_msg()
        for field, value in zip(("x", "y", "z"), xyz):
            setattr(message.transform.translation, field, float(value))
        for field, value in zip(("x", "y", "z", "w"), rotation.as_quat()):
            setattr(message.transform.rotation, field, float(value))
        self.subscriptions["/tf_static" if static else "/tf"](TFMessage(transforms=[message]))

    def observe_tag(self, xyz, rotation):
        tag = TagElement()
        tag.id, tag.pose.header.frame_id = 7, "body"
        for field, value in zip(("x", "y", "z"), xyz):
            setattr(tag.pose.pose.position, field, float(value))
        for field, value in zip(("x", "y", "z", "w"), rotation.as_quat()):
            setattr(tag.pose.pose.orientation, field, float(value))
        for _ in range(3):
            tag.pose.header.stamp = self.now().to_msg()
            self.subscriptions["fault_detector/state/base_tags"](TagElementArray(elements=[tag]))
            self.seconds += .1


def test_rgbd_point_is_refined_saved_and_revisited_from_new_robot_poses(tmp_path, monkeypatch, request):
    # Flat camera plane z=1; camera is translated and turned 90 degrees about Y.
    capture, _ = capture_with_surface()
    capture.reference_view.controlled_frame_pose_object = pose_at(
        [.3, -.2, .4], Rotation.from_euler("y", 90, degrees=True),
    )
    pixel = ImagePoint(u=59, v=45)
    surface = np.array([1.3, -.2 + (45 - 40.5) / 600, .4 - (59 - 40.5) / 600])
    aligned_xyz = surface - [.25, 0, 0]
    mount_rotation = Rotation.from_euler("x", 90, degrees=True)
    mount_xyz = np.array([.12, -.04, .08])
    mount = pose_at(mount_xyz, mount_rotation)
    attachments = FakeSensorAttachmentController()
    attachment = attachments.require_motion_attachment()
    attachment.hand_to_probe = lambda: mount
    monkeypatch.setattr(attachments, "require_motion_attachment", lambda: attachment)

    # Deliver sensor messages through the subscriptions of a normally initialized source.
    bus = SensorBus()
    source = ProbeSetupMotionStateSource(bus)
    request.addfinalizer(source._tf_listener.unregister)
    request.addfinalizer(source.close)
    bus.transform("map", "odom", [0, 0, 0], Rotation.identity())
    bus.transform("flat_body", "body", [0, 0, 0], Rotation.identity(), static=True)
    bus.transform("hand", "hall_probe_probe", mount_xyz, mount_rotation, static=True)
    bus.transform("hand", "hand_color_image_sensor", [0, 0, 0],
                  Rotation.from_euler("y", 90, degrees=True), static=True)
    teach_translation = np.array([.4, -.3, .2])
    teach_rotation = Rotation.from_euler("z", 90, degrees=True)
    bus.observe_tag(teach_translation, teach_rotation)
    bus.subscriptions["/depth_registered/hand/camera_info"](capture.depth_camera_info)
    bus.subscriptions["/depth_registered/hand/image"](make_depth([.37] * 41 * 41, 41, 41))

    commands = FakeCommandController()
    references = MultiReferenceViewRepository(tmp_path / "objects")
    probe = ProbeSetupCoordinator(
        SetupCoordinator(commands), references, attachments, motion_state_source=source,
    )
    state = probe.create_object(probe.open_context("probe-ui").context, "motor", "Motor")
    state = probe.create_routine(state.context, "motor", "magnetic_scan", "Magnetic scan", 7, "36h11")
    references.object_repository.set_routine_safe_approach_pose(
        "motor", "magnetic_scan", pose_at([.8, 0, 0], mount_rotation),
    )
    reference_tag = source.reference_tag(7)
    for message in (capture.rgb_image, capture.depth_image, capture.rgb_camera_info, capture.depth_camera_info):
        message.header.frame_id = "hand_color_image_sensor"
        message.header.stamp = reference_tag.pose.header.stamp
    references.save_reference_views("motor", "magnetic_scan", [CapturedReferenceView(
        slot_index=0, camera_id="hand", fixed_frame="odom", reference_tag=reference_tag,
        reference_view=ReferenceView(
            controlled_frame="hand_color_image_sensor",
            controlled_frame_pose_object=capture.reference_view.controlled_frame_pose_object,
        ),
        rgb_image=capture.rgb_image, depth_image=capture.depth_image,
        rgb_camera_info=capture.rgb_camera_info, depth_camera_info=capture.depth_camera_info,
    )])
    state = probe.select_reference_pixel(state.context, "slot1_hand", pixel, "surface_fit", .03, .25)
    assert_pose(state.setup.aligned_preapproach_pose_object, aligned_xyz, mount_rotation)
    assert_pose(state.setup.probe_pose_object, surface - [.03, 0, 0], mount_rotation)
    state = probe.begin_refinement(state.context)

    def observe_probe(xyz, rotation):
        hand_rotation = teach_rotation * rotation * mount_rotation.inv()
        hand_xyz = teach_translation + teach_rotation.apply(xyz) - hand_rotation.apply(mount_xyz)
        bus.seconds += .1
        bus.transform("body", "hand", hand_xyz, hand_rotation)

    def move(kind, achieved_xyz, achieved_rotation, **kwargs):
        nonlocal state
        operation = probe.prepare_motion(state.context, ProbeMotionRequest(kind, **kwargs))
        probe.submit_motion(operation)
        assert commands.submitted[-1:] == [operation.request]
        observe_probe(achieved_xyz, achieved_rotation)
        commands.succeed(operation.request)
        state = probe.snapshot(probe.context(state.context.context_id, "probe-ui"))
        return operation.request.command

    observe_probe([.8, 0, 0], mount_rotation)
    move(ProbeMotionKind.MOVE_SAFE_APPROACH, [.8, 0, 0], mount_rotation)
    move(ProbeMotionKind.ORIENT_TO_SURFACE, [.8, 0, 0], mount_rotation)
    taught_command = move(ProbeMotionKind.MOVE_ALIGNED_PREAPPROACH, aligned_xyz, mount_rotation)
    tf = SimpleNamespace(
        _tf_buffer=source._tf_buffer,
        lookup_a_tform_b=lambda target, origin, **_kwargs: source._tf_buffer.lookup_transform(target, origin, Time()),
    )
    planner = ProbeMotionPlanner(tf, ArmMotionSpeedPolicy())
    live_tags = SimpleNamespace(motion_tag=source.reference_tag)
    taught_target = planner.resolve_tag(executable_path(taught_command)[0], live_tags)
    assert_pose(taught_target.target.pose, teach_translation + teach_rotation.apply(aligned_xyz),
                teach_rotation * mount_rotation)

    # The operator translates in probe Y/Z and turns 10 degrees about probe Z.
    approved_xyz = aligned_xyz + [0, -.01, .02]
    approved_rotation = mount_rotation * Rotation.from_euler("z", 10, degrees=True)
    adjustment = move(ProbeMotionKind.ADJUST_ALIGNED_PREAPPROACH, approved_xyz, approved_rotation,
                      translation=Vector3Data(0., .02, .01), yaw_rad=np.deg2rad(10.))
    assert adjustment.command_id is CommandID.MOVE_ARM_RELATIVE
    assert adjustment.offset.frame_id == "hall_probe_probe"
    assert_pose(adjustment.offset, [0, .02, .01], Rotation.from_euler("z", 10, degrees=True))
    bus.subscriptions["/depth_registered/hand/image"](make_depth([.37] * 41 * 41, 41, 41))
    state = probe.approve_aligned_pose(state.context)
    assert_pose(state.setup.aligned_preapproach_pose_object, approved_xyz, approved_rotation)
    request_id = "9b361339-3d85-4a2e-a5c3-88cf9a6d4872"
    state = probe.begin_finalization(state.context, request_id, True)
    state = probe.approve_probe_geometry_for_finalization(state.context, request_id)
    assert_pose(state.setup.probe_pose_object,
                approved_xyz + approved_rotation.apply([.25 - .03, 0, 0]), approved_rotation)
    probe.save_probe_point_for_finalization(state.context, request_id, "front", "Front", .01, .1, 1.)

    # A fresh repository reads the saved point from disk, with no draft access.
    repository = ObjectRepository(tmp_path / "objects")
    saved = repository.load("motor").get_routine("magnetic_scan").get_probe_point("front")
    assert saved.reference_pixel == pixel and saved.reference_view_id == "slot1_hand"
    assert_pose(saved.aligned_preapproach_pose_object, approved_xyz, approved_rotation)
    assert saved.final_probe_pose_object is None  # Surface points replay a live distance approach.
    intent = OperationalIntent(
        intent=OperationalIntent.INTENT_MOVE_SAVED_PROBE_ALIGNED_PREAPPROACH,
        object_id="motor", routine_id="magnetic_scan", probe_point_id="front",
    )
    command = saved_probe_command(intent, repository, source, attachments, ProbeSetupMotionCommandFactory())
    step, = executable_path(command)
    original_offset = deepcopy(step.offset)

    # Change map->odom alone, robot pose alone, then both. Body-relative targets
    # follow the live object observation and must not inherit the map change.
    for translation, angles, map_xyz, map_yaw in (
        (teach_translation, [0, 0, 90], [5, -3, .2], 35),
        ([.7, .1, -.2], [0, 0, 0], [0, 0, 0], 0),
        ([.2, -.4, .3], [20, -15, 70], [-4, 2, .1], -55),
    ):
        rotation = Rotation.from_euler("xyz", angles, degrees=True)
        bus.seconds += 5.  # Previous observations fall outside the stabilization window.
        bus.transform("map", "odom", map_xyz, Rotation.from_euler("z", map_yaw, degrees=True))
        bus.observe_tag(translation, rotation)
        resolved = planner.resolve_tag(step, live_tags)
        expected_xyz = translation + rotation.apply(approved_xyz)
        expected_rotation = rotation * approved_rotation
        assert_pose(resolved.target.pose, expected_xyz, expected_rotation)
        assert resolved.target.header.frame_id == "body"
        assert resolved.sensor_id == "hall_probe"
        hand = planner.probe_target_to_hand_target(resolved.target, resolved.sensor_id)
        hand_rotation = expected_rotation * mount_rotation.inv()
        assert_pose(hand.pose, expected_xyz - hand_rotation.apply(mount_xyz), hand_rotation)

    assert step.offset == original_offset
    assert repository.load("motor").get_routine("magnetic_scan").get_probe_point("front") == saved
    intent.intent = OperationalIntent.INTENT_MOVE_SAVED_PROBE_CLOSE_TO_SURFACE
    approach = saved_probe_command(intent, repository, source, attachments, ProbeSetupMotionCommandFactory())
    assert approach.target_surface_distance_m == .03
    assert approach.aligned_preapproach_distance_m == .25
    assert approach.offset == command.offset
