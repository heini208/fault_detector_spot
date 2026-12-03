"""Small navigation setup fixture shared by coordinator and boundary tests."""

from pathlib import Path

from fault_detector_spot.shared.geometry.models import PoseData
from fault_detector_spot.application.controllers.command_controller import CommandControllerStatus
from fault_detector_spot.application.coordinators.setup_coordinator import SetupCoordinator
from fault_detector_spot.application.coordinators.navigation_setup_coordinator import NavigationSetupCoordinator
from fault_detector_spot.mapping.repository.map_artifact_store import MapArtifactStore
from fault_detector_spot.mapping.repository.map_repository import MapRepository


class FakeCommandController:
    def __init__(self):
        self.listeners = []
        self.submitted = []
        self.cancelled = []

    def add_status_listener(self, listener):
        self.listeners.append(listener)

    def remove_status_listener(self, listener):
        self.listeners.remove(listener)

    def submit(self, request):
        self.submitted.append(request)
        return request.request_id

    def cancel(self, request_id):
        self.cancelled.append(request_id)
        return request_id

    def emit(self, request, state, detail=""):
        status = CommandControllerStatus(
            request=request,
            state=state,
            detail=detail,
        )
        for listener in tuple(self.listeners):
            listener(status)


def map_pose(x=1.0):
    pose = PoseData.identity()
    pose.position.x = x
    return pose


def coordinator(tmp_path: Path):
    command_controller = FakeCommandController()
    shared = SetupCoordinator(command_controller)
    navigation = NavigationSetupCoordinator(
        setup_coordinator=shared,
        map_repository=MapRepository(tmp_path),
        map_artifacts=MapArtifactStore(tmp_path),
        current_pose=lambda: map_pose(),
        visible_tag_pose={7: map_pose(7.0)}.get,
    )
    return navigation, command_controller
