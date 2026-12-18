# Software and test references

These links identify the revisions used to interpret the observations in the hardware test protocol. The test numbers refer to the hardware trials. The software checks at a given revision provide a separate record of the expected behaviour.

## Software tests

The [verification record](https://github.com/heini208/fault_detector_spot/blob/bb0a50200d39c434b91af709d7b4dff029198f4a/documentation/testing.md#final-verification-record) gives the commands and results for the 5,378 tests run at revision [18c4dd2](https://github.com/heini208/fault_detector_spot/tree/18c4dd2) with native MoveIt planning enabled.

## Sensor head

The [firmware documentation](https://github.com/heini208/fault_detector_sensor/blob/d4c785b3d717738dc7800881f1f51ee1343f9da3/README.md) describes the acquisition service and connection to the micro-ROS agent in S3 and S5. The [mount configuration](sensors/bmm150_probe.yaml) specifies the hand-to-probe transform and both recorded channels. U1 and U7 cover the status display and access to saved measurements.

## Interface and command handling

The interface references below use the same revision, 0eecaf81, throughout.

| Test | Subject | Implementation and related tests |
| --- | --- | --- |
| U1 | Robot status and command progress | [`shared/status_overview_panel.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/shared/status_overview_panel.py), [`fault_detector_ui.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/fault_detector_ui.py) |
| U2 | Error messages and full details | [`fault_detector_ui.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/fault_detector_ui.py), [`shared/expandable_status_label.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/shared/expandable_status_label.py), [`operator_control/test_application_failure_feedback.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/test/workflows/operator_control/test_application_failure_feedback.py) |
| U3 | Arm and base movement controls | [`shared/control_helper.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/shared/control_helper.py), [`navigation/base_movement_controls.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/navigation/base_movement_controls.py), [`manipulation/controls.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/manipulation/controls.py) |
| U4 | Maps, waypoints and landmark feedback | [`navigation/controls.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/navigation/controls.py), [`navigation/landmark_feedback.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/navigation/landmark_feedback.py), [`fault_detector_ui.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/fault_detector_ui.py) |
| U5 | Object and routine selection | [`inspection/controls.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/inspection/controls.py), [`inspection/routine_navigation_controls.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/inspection/routine_navigation_controls.py) |
| U6 | Probe point setup and disabled buttons | [`inspection/probe_refinement_dialog.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/inspection/probe_refinement_dialog.py), [`inspection/finalizing_controls.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/inspection/finalizing_controls.py) |
| U7 | Saved probe points and sensor readings | [`inspection/saved_probe_controls.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/inspection/saved_probe_controls.py), [`fault_detector_ui.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/fault_detector_ui.py) |
| U8 | Recording and replaying commands | [`recording/controls.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/recording/controls.py) |
| U9 | Software stop, reset and arm recovery | [`fault_detector_ui.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/fault_detector_ui.py), [`operator_control/test_application_failure_feedback.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/test/workflows/operator_control/test_application_failure_feedback.py), [`planning_safety/test_software_stop_ui_api.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/test/workflows/planning_safety/test_software_stop_ui_api.py) |
| U10 | Sensor setup and application settings | [`sensor/controls.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/sensor/controls.py), [`settings/basic_settings_page.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/settings/basic_settings_page.py), [`settings/advanced_settings_page.py`](https://github.com/heini208/fault_detector_spot/blob/0eecaf810e083a5d527ca37110df487b3b406bfc/fault_detector_spot/ui/settings/advanced_settings_page.py) |

## Software stop (ST1)

The application requests cancellation of the active action. The driver receives the request and passes a stop command to Spot. The following references locate the steps in that sequence. Confirmation of cancellation alone does not establish when the robot stopped moving.

- [Requesting cancellation](https://github.com/heini208/fault_detector_spot/blob/ae4cff8babcbf80585500768e55fa3f7bc43d33d/fault_detector_spot/application/behaviour_tree/behaviours/robot_command_resources.py#L325-L356)
- [Preparing the arm for stow](https://github.com/heini208/fault_detector_spot/blob/ae4cff8babcbf80585500768e55fa3f7bc43d33d/fault_detector_spot/manipulation/arm_movement_executor.py#L2388-L2440)
- [Handling cancellation in the driver](https://github.com/rai-opensource/spot_ros2/blob/77160178c644bd3ce7175e0ab027ee8a8a529088/spot_driver/spot_driver/spot_ros2.py#L2335-L2341)
- [Sending the stop command through the wrapper](https://github.com/rai-opensource/spot_wrapper/blob/8a2cbbd6295cc4c549af4a02d7a19618558c15be/spot_wrapper/wrapper.py#L1116-L1125)
