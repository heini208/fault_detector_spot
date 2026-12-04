"""Clearance recovery emits one backward sensor-frame step and restores selection."""

from fault_detector_msgs.msg import ProbeSetupMotionIntent
from fault_detector_spot.inspection.setup.probe_refinement_session import RefinementStage
from workflows.point_teaching.test_probe_surface_navigation import application, wizard


def test_alignment_back_away_submits_sensor_step_and_restores_selected_frame(wizard):
    controls, *_ = wizard
    motions = []
    controls.ui.probe_setup_client.execute_motion = lambda intent: motions.append(intent) or "motion"
    dialog = controls.refinement_dialog
    dialog.show_stage(RefinementStage.ALIGNMENT)
    controls.refine_frame_dropdown.setCurrentIndex(controls.refine_frame_dropdown.findData("body"))
    controls.refine_translation_step_field.setText("0.02")
    assert dialog.back_away_surface_button.isVisible()

    dialog.back_away_surface_button.click()

    intent, = motions
    assert intent.operation == ProbeSetupMotionIntent.OPERATION_ADJUST_ALIGNED_PREAPPROACH
    assert intent.frame == ProbeSetupMotionIntent.FRAME_SENSOR
    assert (intent.translation.x, intent.translation.y, intent.translation.z) == (-.02, 0., 0.)
    assert controls.refine_frame_dropdown.currentData() == "body"
