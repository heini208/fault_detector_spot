"""Contract guards for authoritative active-sensor motion ownership."""

from pathlib import Path


ROOT = Path(__file__).parents[1] / "fault_detector_spot"


def source(relative):
    return (ROOT / relative).read_text(encoding="utf-8")


def test_application_injects_one_attachment_authority_at_construction():
    application = source("application/api/application_api_node.py")

    assert "self.sensor_attachment_controller = SensorAttachmentController(" in (
        application
    )
    assert "self.command_controller.add_request_preparer(" in application
    assert "sensor_attachment_controller=(" in application
    assert "set_sensor_attachment_controller" not in application


def test_transport_and_workflows_use_public_coordinator_boundaries():
    api = source("application/api/probe_setup_api.py")
    application = source("application/api/application_api_node.py")
    setup = source("application/coordinators/setup_coordinator.py")
    workflow_paths = (
        "application/coordinators/navigation_setup_coordinator.py",
        "application/coordinators/probe_reference_capture_coordinator.py",
        "application/coordinators/probe_refinement_controller.py",
        "application/coordinators/probe_setup_coordinator.py",
        "application/api/navigation_setup_api.py",
        "application/api/probe_reference_capture_api.py",
    )
    workflows = "\n".join(source(path) for path in workflow_paths)

    assert ".refinement_controller" not in api
    assert ".object_repository" not in api
    assert "coordinator.reference_repository" not in api
    assert "self.preview_source = preview_source" in api
    assert "ProbeReferencePreviewSource(reference_repository)" in application
    assert "ProbeSurfaceVerificationApi" not in application
    assert ".setup_coordinator.is_current" not in api
    assert "def cancel_operation(" in setup
    assert "def require_command_lane_idle(" in setup
    assert ".setup_coordinator.command_controller" not in workflows
    assert "probe_setup_coordinator.setup_coordinator" not in workflows
    assert "self.coordinator.setup_coordinator" not in workflows
    assert "coordinator._context_lock" not in workflows
    assert "coordinator._selected_draft" not in workflows
    assert "set_sensor_attachment_controller" not in workflows
