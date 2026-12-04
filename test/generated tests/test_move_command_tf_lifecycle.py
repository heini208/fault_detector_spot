"""Validate movement TF preparation and shared RobotCommand resources."""

def test_shared_robot_command_resources_have_explicit_teardown():
    from unittest.mock import Mock
    from fault_detector_spot.application.behaviour_tree.behaviours.robot_command_resources import RobotCommandResources

    resources = RobotCommandResources()
    expected = []
    for field, method in (
        ("_tf_listener", "shutdown"), ("_arm_contact_telemetry", "close"),
        ("_arm_state_source", "destroy"), ("_arm_joint_state_source", "destroy"),
        ("_posture_state_source", "destroy"),
    ):
        owner = Mock()
        setattr(resources, field, owner)
        expected.append(getattr(owner, method))
    arm, base, client = Mock(), Mock(), Mock()
    resources._arm_movement_executors[""] = arm
    resources._base_movement_executors[""] = base
    resources._clients[""] = client
    expected.extend((arm.shutdown, base.shutdown, client.destroy))
    resources.report_shutdown_confirmed()
    resources.close()
    resources.close()
    for release in expected:
        release.assert_called_once()
