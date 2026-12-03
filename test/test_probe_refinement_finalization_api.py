"""10.05/10.07: saved data and recovery remain visible after failed retraction."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time
from fault_detector_msgs.action import FinalizeProbeRefinement
from fault_detector_msgs.msg import ProbeSetupState

from fault_detector_spot.application.api import probe_refinement_finalization_api as module
from fault_detector_spot.application.coordinators.probe_refinement_finalization_coordinator import (
    FinalizationPhase,
)


@pytest.fixture
def api(monkeypatch):
    monkeypatch.setattr(module, "ActionServer", Mock())
    node, adapter = Mock(), Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    adapter.message.side_effect = lambda snapshot, operation, state, detail, **kw: (
        ProbeSetupState(state=state, detail=detail, **kw)
    )
    value = module.ProbeRefinementFinalizationApi(
        node, Mock(), Mock(), adapter, admission=Mock(),
    )
    yield value
    value.close()


@pytest.mark.parametrize("phase,cancelled,expected", [
    pytest.param(FinalizationPhase.RETRACTING_TO_SAFE, False, ProbeSetupState.STATE_RUNNING,
                 id="return-in-progress"),
    pytest.param(FinalizationPhase.RECOVERY_REQUIRED, False, ProbeSetupState.STATE_FAILED,
                 id="saved-but-return-failed"),
    pytest.param(FinalizationPhase.RECOVERY_REQUIRED, True, ProbeSetupState.STATE_CANCELLED,
                 id="saved-but-return-cancelled"),
])
def test_feedback_reports_saved_point_and_actual_return_outcome(api, phase, cancelled, expected):
    handle = Mock(is_cancel_requested=cancelled)
    snapshot = SimpleNamespace(refinement=SimpleNamespace(recovery_message="Return blocked"))

    api._publish_feedback(handle, phase, True, snapshot, "save-request")

    feedback = handle.publish_feedback.call_args.args[0]
    assert feedback.probe_point_saved
    assert feedback.state.state == expected
    assert feedback.state.request_id == "save-request"
    assert api.state_publisher.publish.call_args.args == (feedback.state,)
    if phase is FinalizationPhase.RECOVERY_REQUIRED:
        assert feedback.phase == FinalizeProbeRefinement.Feedback.PHASE_RECOVERY_REQUIRED
        assert feedback.state.detail == "Return blocked"


@pytest.mark.parametrize("cancelled,expected", [
    pytest.param(False, ProbeSetupState.STATE_FAILED, id="failed"),
    pytest.param(True, ProbeSetupState.STATE_CANCELLED, id="cancelled"),
])
def test_lost_context_still_reports_saved_point_and_required_recovery(api, cancelled, expected):
    goal = FinalizeProbeRefinement.Goal(client_id="operator", context_id="setup")
    handle = Mock(is_cancel_requested=cancelled)

    result = api._abort(handle, goal, "save-request", True, None, "Context lost")

    assert result.probe_point_saved
    assert result.state.state == expected
    assert (result.state.client_id, result.state.context_id, result.state.request_id) == (
        "operator", "setup", "save-request",
    )
    assert result.state.refinement_recovery_required
    assert result.state.refinement_recovery_message == "Context lost"
    assert handle.canceled.call_count == int(cancelled)
    assert handle.abort.call_count == int(not cancelled)
    handle.succeed.assert_not_called()
