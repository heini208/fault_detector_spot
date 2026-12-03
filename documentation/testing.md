# Workflow verification

The suite protects the complete system behind **Autonomous Probe-Point Inspection
with Spot: Repeatable Sensor Data Capture for Non-Invasive Fault Monitoring**.
Manual control, custom waypoints, mapping, UI feedback, sensor configuration and
recovery are part of that workflow. Research questions cross subsystem boundaries.

Use the checks below for a release or thesis demonstration. They follow all 71
use cases in the 15 feature files under the thesis's
`notes/fault-detector-spot/sequence-diagrams/` directory. Numbers refer to those
feature files; the counts include each workflow heading, excluding implementation
references. Automated links are useful entry points, not a claim that one file
verifies an entire feature or its physical performance.

## Automated checks

From the package root, with the ROS workspace environment sourced:

```bash
# Pure contracts; the runner rejects ROS and Qt imports.
python3 ci/run_pure_tests.py -q

# Offline contracts and interactions with controlled external boundaries.
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q test \
  --ignore=test/test_preview_executor_responsiveness.py

# Separate local ROS integration: private domain, local nodes, no robot commands.
ROS_LOCALHOST_ONLY=1 QT_QPA_PLATFORM=offscreen python3 -m pytest \
  -p no:rerunfailures -q test/test_preview_executor_responsiveness.py
```

The shared fixture isolates settings and runtime files under a temporary
`ROS_HOME`. A passing offline run establishes software behavior under the test
inputs. Actual positioning accuracy, force response, network timing, sensor
quality and visual usability require the manual and experimental evidence below.

## Manual checks by workflow

Use a disposable map, object, routine, recording and sensor definition for edit
and deletion checks. Record each result as **pass**, **fail**, or **not run**, with
the setup, observed outcome and evidence location. A skipped physical check is
not a pass. For movement, use the normal supervised robot test procedure and
approved contact targets.

### 01 Monitoring and safety — 4 use cases

Exercise UI feedback, localization feedback, stop and latch clearing, and
recovery stow. Check that connection, command, battery, navigation, queue, tag,
head and recording states remain readable at the intended window size. The stop
control must remain visible and reachable. Stop during queued and active work:
no subsequent motion should start; clearing the latch alone must not move Spot.
Recovery stow must reflect its actual availability and completion.

Automated entry points: [stop UI and API](../test/test_software_stop_ui_api.py),
[stop ownership](../test/test_latched_software_stop_owner.py),
[battery feedback](../test/test_battery_status.py).

### 02 Force guarding and contact handling — 3 use cases

Set sensitivity and backoff; perform a supervised guarded movement; inspect its
diagnostic evidence. Check the displayed outcome against contact, confirmed
stop and any retreat. Missing force feedback must produce a bounded failure.
Keep intended contact separate from unexpected contact in experiment records.

Automated: [force monitor](../test/test_guarded_probe_monitor.py),
[guarded execution](../test/test_guarded_arm_movement_executor.py).

### 03 Planning and collision handling — 4 use cases

Plan with the selected head and obstacles, inspect that scene in RViz, try an
approved one-shot environmental bypass, and resolve a planning rejection.
A rejection must explain the failure without starting the rejected motion.
The next command must return to the ordinary collision policy. Check that the
physical head and displayed geometry agree after changing attachments.

Automated: [planner](../test/test_moveit_arm_planner.py),
[head geometry](../test/test_moveit_sensor_head.py).

### 04 Manual arm and gripper control — 4 use cases

Move relative to a tag, move by a hand offset, use ready/stow/gripper controls,
and insert a wait. Verify selected frame, direction, distance, speed and ordering.
Try invalid input and an unavailable tag: show a useful rejection and no motion.
Gripper feedback must describe measured state, including an externally changed
opening. An interrupted wait must not release later queued motion.

Automated: [manual dispatch](../test/test_manual_movement_dispatch.py),
[input validation](../test/test_motion_input_validation.py),
[gripper](../test/test_gripper_execution.py).

### 05 Manual base movement and posture — 3 use cases

Move by an offset, move relative to a tag, and change posture or working height.
Check direction, selected walking profile and settled completion. Moving a
height slider alone must not send a command. After a height change, walking must
use its normal height policy. Observe stale posture/tag feedback and exhausted
corrections as failures rather than success.

Automated: [height workflow](../test/test_body_height.py),
[base corrections](../test/test_base_goal_corrections.py),
[posture controls](../test/test_posture_toggle.py).

### 06 Surface alignment and approach — 3 use cases

Align and inspect distance, approach a positive standoff, then perform an approved
contact search. Check probe-tip direction and distinguish the camera action from
probe-tip actions. Missing or stale depth, an unconfirmed head, or an unreachable
target must not produce an accepted success. Compare indicated distance with an
independent reference when using it as experimental accuracy evidence.

Automated: [surface actions](../test/test_surface_action_controls.py),
[surface approach](../test/test_probe_surface_approach.py).

### 07 Mapping and navigation — 5 use cases

Create a map, reopen it for navigation or extension, teach and revisit a custom
waypoint, save a selected visible tag as a landmark, then delete obsolete data.
Use a waypoint name unrelated to the tag ID. Check map identity on queued
navigation, localization feedback, and retained saved data after restart. Try a
missing waypoint and lost localization; neither may report arrival. Review
requested versus confirmed landmark corrections in the feedback history.

Automated: [navigation setup](../test/test_navigation_setup_coordinator.py),
[active-map admission](../test/test_waypoint_active_map.py),
[landmark feedback](../test/test_landmark_feedback.py).

### 08 Sensor configuration — 5 use cases

Define a probe and geometry, choose channels, switch probes or select the bare
hand, connect a head to the micro-ROS agent, and edit or retire a mount. Reopen
the definition and verify transform, units, channels and geometry. Pending
selection must remain distinct from confirmed attachment. Check offline and
mismatched-head feedback; inspect endpoint reveal/copy controls and reconnect.

Automated: [registry](../test/test_sensor_registry_creation.py),
[attachment transport](../test/test_sensor_attachment_client.py),
[head connection](../test/test_sensor_head_connection.py).

### 09 Objects and routine preparation — 10 use cases

Select a routine; create an object and tagged routine; assign and clear its map
and waypoint; navigate there; save base position and height; save the shared safe
arm pose; return to each saved pose; start, resume and abort setup; delete a
routine and an object. Verify persistence after reopening and independence of
other objects/routines. Changing selection during pending work must not apply a
late result to the newly selected routine.

Automated: [definition controls](../test/test_inspection_definition_management_rework.py),
[routine navigation](../test/test_routine_navigation_commands.py),
[setup concurrency](../test/test_probe_setup_concurrency.py).

### 10 Point creation and refinement — 7 use cases

Create surface-relative and fully custom points; teach/edit an ordered path;
fine-adjust and inspect alignment; save and retract; pause/resume/retry; leave
unsaved and exercise failed-retraction feedback. Check the saved geometry and
path after reopening. Orientation changes must preserve unrelated candidate
state. A save request must not be presented as completed retraction; failed or
cancelled motion must not leave the UI claiming the candidate was reached.

Automated: [custom workflow](../test/test_custom_probe_workflow.py),
[setup coordinator](../test/test_probe_setup_coordinator.py),
[path controls](../test/test_pre_approach_path_ui.py).

### 11 Saved point execution — 4 use cases

Position a saved surface point without recording, do the same for a custom
point, execute and record, then delete a point. Repeat a visit after repositioning
Spot and check object-relative targeting using a fresh observation. Compare
success, cancellation, lost reference and recording failure. Queue a second
point and verify ordering and the association of feedback with the right point.

Automated: [execution](../test/test_execute_probe_point.py),
[live geometry](../test/test_saved_probe_motion_live_geometry.py),
[saved-point queue](../test/test_saved_probe_queue.py).

### 12 Measurement recording — 3 use cases

Capture a manual measurement, inspect a rejected start, and find samples from
successful and partial attempts. Start/Stop text and active appearance must
follow recording state. The folder control must open the configured root.
Verify object, routine, point (or manual context), head and channel identity
against the files. Distinguish acquisition timestamps from receipt timestamps,
physical samples from geometry-only data, and gaps from empty channels.

Automated: [recording controls](../test/test_sensor_acquisition_controls.py),
[recording sources](../test/test_measurement_recording_sources.py),
[measurement storage](../test/test_measurement_repository.py).

### 13 Command recording and playback — 7 use cases

Capture a sequence, replace it, temporarily exclude actions, configure retries,
configure continuation past a failed group, play it, then delete it. Check the
saved order and selected policy after reopening. Rejected actions must not be
recorded as executed commands. On failure, verify the retry limit, recovery
prerequisite and skipped group; cancellation must not start the next command.

Automated: [recording persistence](../test/test_recording_repository.py),
[command lifecycle](../test/test_command_lifecycle_consumers.py),
[recovery and skip](../test/test_collision_recording_skip.py).

### 14 Settings — 6 use cases

Set startup/manual defaults, endpoint accuracy and correction counts, force and
approach parameters, observation/tag options, and navigation/planner limits;
apply, discard and reset edits. Check units, bounds, saved values after restart
and the restart notice. Invalid saves must preserve the previous file. Editing
one tab must preserve other settings; resetting must restore inherited defaults.

Automated: [basic settings](../test/test_basic_settings.py),
[advanced settings](../test/test_advanced_settings.py),
[persistence](../test/test_settings_persistence.py).

### 15 Installation and diagnostics — 3 use cases

Install/check a workstation, start a configured session, and trace a failed
command, recording or interrupted shutdown. Follow the README prerequisites in
a fresh supported environment for installation evidence. Locate a failure's
request and result in logs and its partial recording if one exists. On shutdown,
verify that outstanding work is accounted for and owned processes/resources end.

Automated: [installation](../test/test_workspace_install.py),
[shutdown reconciliation](../test/test_shutdown_reconciliation.py).

## Evidence for the research questions

| Question | Evidence to collect across workflows |
| --- | --- |
| Main system question | Enumerate every planned visit, including failures before a measurement directory exists. Record completed points, elapsed time and operator interventions. |
| RQ1 Repeatable taught points | Repeat object-relative targets across visits/map conditions. Record tip position and orientation in the object frame; use an independent reference for absolute accuracy. |
| RQ2 Arm operation in clutter | Record arrival, planning rejection, force-triggered stop, intended contact, observed unexpected contact and cancellation separately, with duration and scene/head configuration. |
| RQ3 Traceable measurements | Reconcile object, routine, point or manual context, active head, acquisition/receipt timestamps and saved channels. Report physical sample counts, gaps and partial attempts separately from geometry-only records. |
| RQ4 Bounded recovery | Record eligible failures, retry policy and attempts, recovered completeness, return outcome, extra time and manual interventions. Compare with recovery disabled under a matched protocol. |

A useful evidence row is: `revision | scenario | setup/settings | expected |
observed | pass/fail/not run | duration | interventions | log/data/screenshot`.
Screenshots establish presentation; logs and files establish state and data;
physical measurements establish accuracy. Keep those claims distinct.

## Keeping the suite small and readable

- Keep a case when it protects a distinct outcome, boundary, interaction or
  regression relevant to the workflows above. Fewer cases is not itself a goal.
- Merge repeated setup and duplicate observations of one coherent scenario.
  Parameterize genuinely parallel examples with explicit expected outcomes.
- Prefer real domain models, repositories and constructors. Replace external
  transport, hardware and time at their boundaries; do not copy production rules
  into fake implementations or compute expected results with the function tested.
- Assert visible state, dispatched requests, saved data or bounded completion.
  Exact colours, spacing and widget grid coordinates belong in the manual checks.
- Small architecture and packaging guards can remain static when they protect
  an explicit boundary; source text matches alone are not end-to-end evidence.
- Keep independent failure cases separate. Avoid large scenario matrices with
  branches that obscure what failed, sleeps for synchronization, and swallowed
  worker-thread assertions. Check consumers when changing shared test helpers.
- Count helpers and fixtures in reductions. Do not trade deleted test lines for
  a larger test framework or weaken production behavior to accommodate a double.
