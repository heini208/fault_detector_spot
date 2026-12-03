"""Provide the PyQt UI with the typed probe setup API."""

from copy import deepcopy
from functools import partial
from uuid import uuid4

from PyQt5.QtCore import QObject, pyqtSignal
from fault_detector_msgs.action import (
    CaptureProbeReferenceViews,
    ExecuteProbeSetupMotion,
    FinalizeProbeRefinement,
)
from fault_detector_msgs.msg import (
    ProbeSetupIntent,
    ProbeSetupMotionIntent,
    ProbeSetupState,
)
from fault_detector_msgs.srv import (
    CloseSetup,
    ExecuteProbeSetup,
    GetProbeReferencePreview,
)
from rclpy.action import ActionClient

from fault_detector_spot.shared.ros.qos_profiles import APPLICATION_STATE_QOS
from fault_detector_spot.ui.ros.setup_state_order import SetupStateOrder
from fault_detector_spot.ui.ros.command_state_order import CommandStateOrder


def preloaded_reference_view_ids(state):
    """Prioritize the hand and front cameras; other previews load on demand."""
    views = dict(zip(state.reference_camera_ids, state.reference_view_ids))
    return tuple(
        views[camera_id]
        for camera_id in ("hand", "frontleft", "frontright")
        if views.get(camera_id)
    )


class ProbeSetupClient(QObject):
    """Submit probe authoring intent and expose immutable state."""

    state_changed = pyqtSignal(object)
    request_rejected = pyqtSignal(str)
    request_uncertain = pyqtSignal(str)
    transaction_failed = pyqtSignal(int, str)
    finalization_rejected = pyqtSignal(str)
    close_finished = pyqtSignal(bool, str)
    preview_received = pyqtSignal(object)
    preview_rejected = pyqtSignal(str, str)

    def __init__(self, node, client_id: str):
        super().__init__()
        self.node = node
        self.client_id = client_id
        self.context_id = ""
        self._last_state_fingerprint = None
        self._state_order = SetupStateOrder()
        self._command_state_order = CommandStateOrder()
        self._pending_request_id = ""
        self._closing = False
        self._destroyed = False
        self._close_future = None
        self._motion_goal_handles = {}
        self._finalization_goal_handles = {}
        self._capture_goal_handles = {}
        self._action_request_ids = {}
        self._preview_generations = {}
        self._pending_preview_requests = {}
        self._preview_generation = 0
        self._preview_selection = None
        self._execute_client = node.create_client(
            ExecuteProbeSetup,
            "fault_detector/application/execute_probe_setup",
        )
        self._close_client = node.create_client(
            CloseSetup,
            "fault_detector/application/close_probe_setup",
        )
        self._preview_client = node.create_client(
            GetProbeReferencePreview,
            "fault_detector/application/get_probe_reference_preview",
        )
        self._motion_client = ActionClient(
            node,
            ExecuteProbeSetupMotion,
            "fault_detector/application/execute_probe_setup_motion",
        )
        self._finalization_client = ActionClient(
            node,
            FinalizeProbeRefinement,
            "fault_detector/application/finalize_probe_refinement",
        )
        self._capture_client = ActionClient(
            node,
            CaptureProbeReferenceViews,
            "fault_detector/application/capture_probe_reference_views",
        )
        self._state_subscription = node.create_subscription(
            ProbeSetupState,
            "fault_detector/application/probe_setup_state",
            self._receive_state,
            APPLICATION_STATE_QOS,
        )
        self._preview_retry_timer = node.create_timer(
            0.1,
            self._flush_pending_previews,
        )

    def open(self):
        """Open one server-owned probe setup context."""
        if self._closing and self.close_pending:
            return None
        self._closing = False
        intent = ProbeSetupIntent()
        intent.operation = ProbeSetupIntent.OPERATION_OPEN
        return self._send(intent, "")

    def execute(self, intent: ProbeSetupIntent):
        """Submit one probe authoring intent in the current context."""
        if not self.context_id:
            self.request_rejected.emit("Probe setup context is not open")
            return None
        return self._send(intent, self.context_id)

    def execute_motion(self, intent: ProbeSetupMotionIntent):
        """Submit one single-step setup movement in the current context."""
        if self._closing or self._destroyed:
            self.request_rejected.emit("Probe setup is closing")
            return None
        if not isinstance(intent, ProbeSetupMotionIntent):
            raise TypeError("Expected a ProbeSetupMotionIntent message")
        if not self.context_id:
            self.request_rejected.emit("Probe setup context is not open")
            return None
        if self._capture_goal_handles:
            self.request_rejected.emit(
                "Reference capture is already in progress"
            )
            return None
        if not self._motion_client.server_is_ready():
            return None
        goal = ExecuteProbeSetupMotion.Goal()
        goal.client_id = self.client_id
        goal.context_id = self.context_id
        goal.intent = deepcopy(intent)
        local_id = uuid4().hex
        self._motion_goal_handles[local_id] = None
        future = self._motion_client.send_goal_async(
            goal,
            feedback_callback=partial(
                self._receive_motion_feedback,
                local_id,
            ),
        )
        future.add_done_callback(
            partial(self._receive_motion_goal, local_id)
        )
        return local_id

    def finalize_refinement(
        self,
        save_requested: bool,
        probe_point_id: str = "",
        probe_point_display_name: str = "",
        position_tolerance_m: float = 0.01,
        orientation_tolerance_rad: float = 0.087,
        measurement_duration_sec: float = 1.0,
    ):
        """Request server-owned persistence and mandatory retraction."""
        if not isinstance(save_requested, bool):
            raise TypeError("Save requested flag must be a boolean")
        if self._closing or self._destroyed:
            self.request_rejected.emit("Probe setup is closing")
            return None
        if not self.context_id:
            self.request_rejected.emit("Probe setup context is not open")
            return None
        if self._capture_goal_handles:
            self.request_rejected.emit(
                "Reference capture is already in progress"
            )
            return None
        if self._finalization_goal_handles:
            self.request_rejected.emit(
                "Probe refinement finalization is already in progress"
            )
            return None
        if not self._finalization_client.server_is_ready():
            return None
        goal = FinalizeProbeRefinement.Goal()
        goal.client_id = self.client_id
        goal.context_id = self.context_id
        goal.mode = (
            FinalizeProbeRefinement.Goal.MODE_SAVE_AND_RETRACT
            if save_requested
            else FinalizeProbeRefinement.Goal.MODE_RETRACT_WITHOUT_SAVING
        )
        goal.probe_point_id = probe_point_id
        goal.probe_point_display_name = probe_point_display_name
        goal.position_tolerance_m = float(position_tolerance_m)
        goal.orientation_tolerance_rad = float(
            orientation_tolerance_rad
        )
        goal.measurement_duration_sec = float(measurement_duration_sec)
        local_id = uuid4().hex
        self._finalization_goal_handles[local_id] = None
        future = self._finalization_client.send_goal_async(
            goal,
            feedback_callback=partial(
                self._receive_finalization_feedback,
                local_id,
            ),
        )
        future.add_done_callback(
            partial(self._receive_finalization_goal, local_id)
        )
        return local_id

    def capture_reference_views(
        self,
        replace_existing=False,
    ):
        """Request server-owned synchronized reference capture."""
        if self._closing or self._destroyed:
            self.request_rejected.emit("Probe setup is closing")
            return None
        if not isinstance(replace_existing, bool):
            raise TypeError("Replace existing flag must be a boolean")
        if not self.context_id:
            self.request_rejected.emit("Probe setup context is not open")
            return None
        if self._pending_request_id:
            self.request_rejected.emit(
                "A probe setup transaction is already in progress"
            )
            return None
        if self._capture_goal_handles:
            self.request_rejected.emit(
                "Reference capture is already in progress"
            )
            return None
        if not self._capture_client.server_is_ready():
            return None
        goal = CaptureProbeReferenceViews.Goal()
        goal.client_id = self.client_id
        goal.context_id = self.context_id
        goal.replace_existing = replace_existing
        local_id = uuid4().hex
        self._capture_goal_handles[local_id] = None
        self._invalidate_reference_previews()
        future = self._capture_client.send_goal_async(
            goal,
            feedback_callback=partial(
                self._receive_capture_feedback,
                local_id,
            ),
        )
        future.add_done_callback(
            partial(self._receive_capture_goal, local_id)
        )
        return local_id

    def close(self):
        """Cancel active requests and ask the server to retire their context."""
        self._closing = True
        if self._close_future is not None:
            return self._close_future
        if not self.context_id:
            return None
        if not self._close_client.service_is_ready():
            self.close_finished.emit(
                False,
                "Probe setup close service is unavailable",
            )
            return None
        request = CloseSetup.Request()
        request.client_id = self.client_id
        request.context_id = self.context_id
        try:
            future = self._close_client.call_async(request)
        except Exception as exception:
            self.close_finished.emit(False, str(exception))
            return None
        self._close_future = future
        future.add_done_callback(self._receive_close)
        return future

    @property
    def close_pending(self):
        return bool(self.context_id or self._pending_request_id
                    or self._motion_goal_handles or self._finalization_goal_handles
                    or self._capture_goal_handles)

    def request_preview(self, reference_view_id: str):
        """Request one selected context's read-only RGB preview."""
        view_id = reference_view_id.strip()
        if not self.context_id:
            self.preview_rejected.emit(
                view_id,
                "Probe setup context is not open",
            )
            return None
        if not view_id:
            self.preview_rejected.emit(
                view_id,
                "Reference view ID must not be empty",
            )
            return None
        self._preview_generation += 1
        generation = self._preview_generation
        self._preview_generations[view_id] = generation
        if not self._preview_client.service_is_ready():
            self._pending_preview_requests[view_id] = generation
            return None
        return self._send_preview_request(view_id, generation)

    def _send_preview_request(self, view_id, generation):
        request = GetProbeReferencePreview.Request()
        request.client_id = self.client_id
        request.context_id = self.context_id
        request.reference_view_id = view_id
        future = self._preview_client.call_async(request)
        future.add_done_callback(
            partial(
                self._receive_preview,
                view_id,
                generation,
            )
        )
        return future

    def _flush_pending_previews(self):
        if (
            not self.context_id
            or not self._pending_preview_requests
            or not self._preview_client.service_is_ready()
        ):
            return
        pending = tuple(self._pending_preview_requests.items())
        for view_id, generation in pending:
            if self._preview_generations.get(view_id) != generation:
                self._pending_preview_requests.pop(view_id, None)
                continue
            self._pending_preview_requests.pop(view_id, None)
            self._send_preview_request(view_id, generation)

    def _refresh_reference_previews(self, state):
        self._invalidate_reference_previews()
        for view_id in preloaded_reference_view_ids(state):
            self.request_preview(view_id)

    def _invalidate_reference_previews(self):
        """Retire replies for the old dataset without reusing request generations."""
        self._pending_preview_requests.clear()
        self._preview_generations.clear()

    def _send(self, intent, context_id):
        if not isinstance(intent, ProbeSetupIntent):
            raise TypeError("Expected a ProbeSetupIntent message")
        if self._closing or self._destroyed:
            self.request_rejected.emit("Probe setup is closing")
            return None
        if self._pending_request_id:
            self.request_rejected.emit(
                "A probe setup transaction is already in progress"
            )
            return None
        if not self._execute_client.service_is_ready():
            return None
        request = ExecuteProbeSetup.Request()
        request.client_id = self.client_id
        request.context_id = context_id
        request.intent = deepcopy(intent)
        local_id = uuid4().hex
        self._pending_request_id = local_id
        future = self._execute_client.call_async(request)
        future.add_done_callback(
            partial(self._receive_response, local_id, intent.operation)
        )
        return local_id

    def _receive_response(self, local_id, operation, future):
        if self._pending_request_id == local_id:
            self._pending_request_id = ""
        try:
            response = future.result()
        except Exception as exception:
            self.transaction_failed.emit(operation, str(exception))
            self.request_rejected.emit(str(exception))
            return
        self._emit_state(response.state)

    def _receive_state(self, state):
        self._emit_state(state)

    def _emit_state(self, state):
        if state.client_id != self.client_id:
            return
        if self.context_id and state.context_id != self.context_id:
            return
        accepted = self._command_state_order.accept(state)
        if not accepted and not self._command_state_order.is_duplicate(state):
            return False
        # An action result may establish correlation after its terminal topic update.
        if state.state in {
            state.STATE_SUCCEEDED, state.STATE_FAILED, state.STATE_CANCELLED,
            state.STATE_STOP_CONFIRMED,
        }:
            for local_id, request_id in tuple(self._action_request_ids.items()):
                if request_id == state.request_id:
                    self._motion_goal_handles.pop(local_id, None)
                    self._finalization_goal_handles.pop(local_id, None)
                    self._capture_goal_handles.pop(local_id, None)
                    self._action_request_ids.pop(local_id, None)
        if not accepted or not self._state_order.accept(state):
            return False
        selection = (
            state.context_id, state.selected_object_id, state.selected_routine_id,
            tuple(state.reference_view_ids), tuple(state.reference_camera_ids),
        )
        if selection != self._preview_selection:
            self._invalidate_reference_previews()
            self._preview_selection = selection
        if state.context_id:
            self.context_id = state.context_id
            if self._closing:
                self.close()
        fingerprint = (
            state.request_id,
            int(state.state),
            int(state.revision),
            state.detail,
            bool(state.refinement_recovery_required),
            state.refinement_recovery_message,
        )
        if fingerprint == self._last_state_fingerprint:
            return True
        self._last_state_fingerprint = fingerprint
        self.state_changed.emit(state)
        return True

    def _receive_close(self, future):
        self._close_future = None
        try:
            response = future.result()
        except Exception as exception:
            self.close_finished.emit(False, str(exception))
            return
        if response.closed:
            self._state_order.close_context(self.context_id)
            self._last_state_fingerprint = None
            self.context_id = ""
            self._invalidate_reference_previews()
            self._preview_selection = None
        self.close_finished.emit(response.closed, response.detail)

    def _receive_preview(self, view_id, generation, future):
        if self._preview_generations.get(view_id) != generation:
            return
        try:
            response = future.result()
        except Exception as exception:
            self.preview_rejected.emit(view_id, str(exception))
            return
        if not response.success:
            self.preview_rejected.emit(view_id, response.detail)
            return
        if response.reference_view_id != view_id:
            self.preview_rejected.emit(
                view_id,
                "Reference preview response does not match its request",
            )
            return
        self.preview_received.emit(response)

    def _receive_motion_goal(self, local_id, future):
        try:
            goal_handle = future.result()
        except Exception as exception:
            self.request_uncertain.emit(str(exception))
            return
        if not goal_handle.accepted:
            self._motion_goal_handles.pop(local_id, None)
            self.request_rejected.emit("Probe setup motion was rejected")
            return
        self._motion_goal_handles[local_id] = goal_handle
        try:
            result_future = goal_handle.get_result_async()
        except Exception as exception:
            self.request_uncertain.emit(str(exception))
            return
        result_future.add_done_callback(
            partial(self._receive_motion_result, local_id)
        )

    def _receive_motion_feedback(self, local_id, feedback_message):
        state = feedback_message.feedback.state
        self._action_request_ids[local_id] = state.request_id
        self._emit_state(state)

    def _receive_motion_result(self, local_id, future):
        try:
            result = future.result().result
        except Exception as exception:
            self.request_uncertain.emit(str(exception))
            return
        self._action_request_ids[local_id] = result.state.request_id
        self._emit_state(result.state)

    def _receive_finalization_goal(self, local_id, future):
        try:
            goal_handle = future.result()
        except Exception as exception:
            self.request_uncertain.emit(str(exception))
            return
        if not goal_handle.accepted:
            self._finalization_goal_handles.pop(local_id, None)
            detail = "Probe refinement finalization was rejected"
            self.finalization_rejected.emit(detail)
            self.request_rejected.emit(detail)
            return
        self._finalization_goal_handles[local_id] = goal_handle
        try:
            result_future = goal_handle.get_result_async()
        except Exception as exception:
            self.request_uncertain.emit(str(exception))
            return
        result_future.add_done_callback(
            partial(self._receive_finalization_result, local_id)
        )

    def _receive_finalization_feedback(
        self,
        local_id,
        feedback_message,
    ):
        state = feedback_message.feedback.state
        self._action_request_ids[local_id] = state.request_id
        self._emit_state(state)

    def _receive_finalization_result(self, local_id, future):
        try:
            result = future.result().result
        except Exception as exception:
            self.request_uncertain.emit(str(exception))
            return
        self._action_request_ids[local_id] = result.state.request_id
        self._emit_state(result.state)

    def _receive_capture_goal(self, local_id, future):
        try:
            goal_handle = future.result()
        except Exception as exception:
            self.request_uncertain.emit(str(exception))
            return
        if not goal_handle.accepted:
            self._capture_goal_handles.pop(local_id, None)
            self.request_rejected.emit(
                "Reference dataset capture was rejected"
            )
            return
        self._capture_goal_handles[local_id] = goal_handle
        try:
            result_future = goal_handle.get_result_async()
        except Exception as exception:
            self.request_uncertain.emit(str(exception))
            return
        result_future.add_done_callback(
            partial(self._receive_capture_result, local_id)
        )

    def _receive_capture_feedback(self, local_id, feedback_message):
        state = feedback_message.feedback.state
        self._action_request_ids[local_id] = state.request_id
        self._emit_state(state)

    def _receive_capture_result(self, local_id, future):
        try:
            result = future.result().result
        except Exception as exception:
            self.request_uncertain.emit(str(exception))
            return
        self._action_request_ids[local_id] = result.state.request_id
        if (
            self._emit_state(result.state)
            and result.state.state == ProbeSetupState.STATE_SUCCEEDED
        ):
            self._refresh_reference_previews(result.state)

    def destroy(self):
        """Destroy client-side ROS resources owned by this adapter."""
        if self._destroyed:
            return
        self.close()
        self._destroyed = True
        self.node.destroy_timer(self._preview_retry_timer)
        self.node.destroy_client(self._execute_client)
        self.node.destroy_client(self._close_client)
        self.node.destroy_client(self._preview_client)
        self._motion_client.destroy()
        self._finalization_client.destroy()
        self._capture_client.destroy()
        self.node.destroy_subscription(self._state_subscription)
        self._motion_goal_handles.clear()
        self._finalization_goal_handles.clear()
        self._capture_goal_handles.clear()
        self._action_request_ids.clear()
        self._invalidate_reference_previews()


__all__ = ["ProbeSetupClient"]
