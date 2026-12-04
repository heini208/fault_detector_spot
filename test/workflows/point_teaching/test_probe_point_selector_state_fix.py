"""Regression tests for persistent reference-selector enablement."""

from fault_detector_spot.ui.inspection.finalizing_controls import FinalizingInspectionControls
from workflows.point_teaching.test_probe_point_guided_workflow import FakeUI, application


def test_reference_selector_stays_enabled_after_state_refresh(application):
    controls = FinalizingInspectionControls(FakeUI())
    dialog = controls.refinement_dialog

    dialog.open_reference_selection(has_existing=True)
    assert not dialog.reference_view_group.isEnabled()

    dialog.enable_reference_selection()
    assert dialog.reference_view_group.isEnabled()

    dialog.update_reference_availability(True)

    assert dialog.reference_view_group.isEnabled()


def test_capture_state_temporarily_disables_reference_selector(application):
    controls = FinalizingInspectionControls(FakeUI())
    dialog = controls.refinement_dialog

    dialog.open_reference_selection(has_existing=True)
    dialog.enable_reference_selection()
    dialog.set_reference_capture_running()

    assert not dialog.reference_view_group.isEnabled()

    dialog.reference_views_ready()

    assert dialog.reference_view_group.isEnabled()
