"""Opt-in native OMPL/FCL check: FAULT_DETECTOR_RUN_NATIVE_MOVEIT=1.

Requires the installed spot_moveit_config/spot_description, MoveIt development
packages, CMake and a C++ compiler. Uses a synthetic head and joint target with
the installed arm model/configuration; no IK, live scene, trajectory execution,
or whole-body safety is claimed. No driver, move_group, or action client starts.
"""

import hashlib
import os
from pathlib import Path
import signal
import subprocess
import sys

import pytest


pytestmark = pytest.mark.skipif(
    os.environ.get("FAULT_DETECTOR_RUN_NATIVE_MOVEIT") != "1",
    reason="Opt in to installed native MoveIt with FAULT_DETECTOR_RUN_NATIVE_MOVEIT=1",
)


def _run(arguments, environment, timeout):
    """Bound compilation/planning and clean up their entire child process group."""
    with subprocess.Popen(arguments, env=environment, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, start_new_session=True) as process:
        try:
            output, _ = process.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            output, _ = process.communicate()
            pytest.fail(f"Native check timed out: {arguments}\n{output}")
        assert process.returncode == 0, f"Native check failed: {arguments}\n{output}"
        return output


def test_native_arm_plan_rejects_goal_blocked_only_by_attached_sensor_head(tmp_path):
    from ament_index_python.packages import get_package_share_directory
    from rclpy.serialization import serialize_message

    from fault_detector_spot.inspection.model.sensor_geometry import (
        MOUNTING_TEMPLATE_ID, MOUNTING_TEMPLATE_REVISION, REFERENCE_MODEL_FINGERPRINT,
        SensorHeadGeometry,
    )
    from fault_detector_spot.manipulation.sensor_head_geometry import (
        sensor_head_attachment, validate_sensor_head_model,
    )
    from fault_detector_spot.shared.geometry.models import PoseData
    from workflows.planning_safety.test_sensor_geometry import binary_stl

    config = Path(get_package_share_directory("spot_moveit_config")) / "config"
    validate_sensor_head_model((config / "spot.urdf").read_text())
    # Closed 6 cm cube at hand X=10 cm; synthetic geometry, not a calibrated mount.
    vertices = [(x, y, z) for x in (0.07, 0.13) for y in (-0.03, 0.03) for z in (-0.03, 0.03)]
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    mesh = binary_stl([[vertices[index] for index in face] for face in faces])
    geometry = SensorHeadGeometry(
        collision_sha256=hashlib.sha256(mesh).hexdigest(), collision_byte_count=len(mesh),
        hand_to_geometry=PoseData.identity(), mounting_template_id=MOUNTING_TEMPLATE_ID,
        mounting_template_revision=MOUNTING_TEMPLATE_REVISION,
        reference_model_fingerprint=REFERENCE_MODEL_FINGERPRINT, mounting_template_verified=False,
    )
    attachment = tmp_path / "head.cdr"
    attachment.write_bytes(serialize_message(sensor_head_attachment(geometry, mesh)))
    environment = dict(os.environ, ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="173",
                       ROS_HOME=str(tmp_path / "ros"))
    source, build = Path(__file__).with_name("native_moveit"), tmp_path / "build"
    _run(["cmake", "-S", str(source), "-B", str(build),
          f"-DPython3_EXECUTABLE={sys.executable}"], environment, 60)
    _run(["cmake", "--build", str(build), "-j2"], environment, 120)
    output = _run([str(build / "native_moveit_check"), str(config), str(attachment)], environment, 30)
    assert "NATIVE_MOVEIT_PASS clear_plan head_only_block restored_plan" in output
