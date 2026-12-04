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
# Thesis verification: workflows plus geometry, persistence and safety contracts.
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q test/workflows

# Remaining regression and infrastructure tests.
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q \
  "test/generated tests" \
  --ignore="test/generated tests/test_preview_executor_responsiveness.py"

# Pure contracts; the runner rejects ROS and Qt imports.
python3 ci/run_pure_tests.py -q

# Offline contracts and interactions with controlled external boundaries.
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q test \
  --ignore="test/generated tests/test_preview_executor_responsiveness.py"

# Native OMPL/FCL planning with the installed model/configuration (opt-in).
FAULT_DETECTOR_RUN_NATIVE_MOVEIT=1 QT_QPA_PLATFORM=offscreen python3 -m pytest \
  -p no:rerunfailures -q test/workflows/planning_safety/test_native_moveit_planning.py

# Separate local ROS integration: private domain, local nodes, no robot commands.
ROS_LOCALHOST_ONLY=1 QT_QPA_PLATFORM=offscreen python3 -m pytest \
  -p no:rerunfailures -q "test/generated tests/test_preview_executor_responsiveness.py"
```

The [`test/workflows/` evidence index](../test/workflows/README.md) is the
starting point for human review. Its subdirectories group all reviewed thesis
verification tests by behavior, including the supporting geometry, persistence
and safety contracts. UI tests stay with their workflows; research questions
can draw evidence from several groups without duplicating tests.

Read the named scenario, its operator input or incoming event, and its visible
state, command or saved-data assertions. The links below provide a short reading
route through the broader evidence directory. The files are moved, not copied;
the full `test` command still discovers them once.

Infrastructure, protocol, cache and architecture checks are grouped in
[`test/generated tests/`](../test/generated%20tests/README.md) and remain part
of the full check. Shared fixtures and test data remain under `test/`; the parent
`conftest.py` preserves imports of helpers from either group. The verification
tests use controlled hardware, process, transport and
clock boundaries; they are not one end-to-end robot run. The three-point
inspection scenario connects playback, saved-point execution and acquisition
files. Planner-adapter integration tests inject responses; the optional native
planning scenario additionally runs installed OMPL/FCL against a real planning
scene. Its compiler/MoveIt prerequisites and exact scope are described below.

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

Automated entry points: [stop UI and API](../test/workflows/planning_safety/test_software_stop_ui_api.py),
[stop ownership](../test/workflows/planning_safety/test_latched_software_stop_owner.py),
[battery feedback](../test/workflows/operator_control/test_battery_status.py),
[command transport](../test/workflows/runtime/test_command_ros_transport.py),
[lost-owner handling](../test/workflows/runtime/test_command_transport_liveness.py),
[stop reconciliation](../test/workflows/runtime/test_command_owner_reconciliation.py).

### 02 Force guarding and contact handling — 3 use cases

Set sensitivity and backoff; perform a supervised guarded movement; inspect its
diagnostic evidence. Check the displayed outcome against contact, confirmed
stop and any retreat. Missing force feedback must produce a bounded failure.
Keep intended contact separate from unexpected contact in experiment records.

Automated: [force monitor](../test/workflows/planning_safety/test_guarded_probe_monitor.py),
[guarded execution](../test/workflows/planning_safety/test_guarded_arm_movement_executor.py).

### 03 Planning and collision handling — 4 use cases

Plan with the selected head and obstacles, inspect that scene in RViz, try an
approved one-shot environmental bypass, and resolve a planning rejection.
A rejection must explain the failure without starting the rejected motion.
The next command must return to the ordinary collision policy. Check that the
physical head and displayed geometry agree after changing attachments.

Automated: [native solver and head collision](../test/workflows/planning_safety/test_native_moveit_planning.py),
[planner](../test/workflows/planning_safety/test_moveit_arm_planner.py),
[head geometry](../test/workflows/planning_safety/test_moveit_sensor_head.py),
[head verification around planning](../test/workflows/planning_safety/test_moveit_sensor_head_planning.py),
[collision policy and cancellation](../test/workflows/planning_safety/test_moveit_collision_planning.py),
[fresh planning frames](../test/workflows/planning_safety/test_guarded_planning_frame_freshness.py).

### 04 Manual arm and gripper control — 4 use cases

Move relative to a tag, move by a hand offset, use ready/stow/gripper controls,
and insert a wait. Verify selected frame, direction, distance, speed and ordering.
Try invalid input and an unavailable tag: show a useful rejection and no motion.
Gripper feedback must describe measured state, including an externally changed
opening. An interrupted wait must not release later queued motion.

Automated: [manual dispatch](../test/workflows/operator_control/test_manual_movement_dispatch.py),
[input validation](../test/workflows/operator_control/test_motion_input_validation.py),
[gripper](../test/workflows/operator_control/test_gripper_execution.py),
[measured arm completion](../test/workflows/operator_control/test_arm_precision_execution.py).

### 05 Manual base movement and posture — 3 use cases

Move by an offset, move relative to a tag, and change posture or working height.
Check direction, selected walking profile and settled completion. Moving a
height slider alone must not send a command. After a height change, walking must
use its normal height policy. Observe stale posture/tag feedback and exhausted
corrections as failures rather than success.

Automated: [height workflow](../test/workflows/operator_control/test_body_height.py),
[base corrections](../test/workflows/operator_control/test_base_goal_corrections.py),
[posture controls](../test/workflows/operator_control/test_posture_toggle.py),
[walking and physical settling](../test/workflows/operator_control/test_base_walking_completion.py).

### 06 Surface alignment and approach — 3 use cases

Align and inspect distance, approach a positive standoff, then perform an approved
contact search. Check probe-tip direction and distinguish the camera action from
probe-tip actions. Missing or stale depth, an unconfirmed head, or an unreachable
target must not produce an accepted success. Compare indicated distance with an
independent reference when using it as experimental accuracy evidence.

Automated: [surface actions](../test/workflows/operator_control/test_surface_action_controls.py),
[surface approach](../test/workflows/planning_safety/test_probe_surface_approach.py).

### 07 Mapping and navigation — 5 use cases

Create a map, reopen it for navigation or extension, teach and revisit a custom
waypoint, save a selected visible tag as a landmark, then delete obsolete data.
Use a waypoint name unrelated to the tag ID. Check map identity on queued
navigation, localization feedback, and retained saved data after restart. Try a
missing waypoint and lost localization; neither may report arrival. Review
requested versus confirmed landmark corrections in the feedback history.

Automated: [navigation setup](../test/workflows/mapping_navigation/test_navigation_setup_coordinator.py),
[map selection UI](../test/workflows/mapping_navigation/test_navigation_map_selection_semantics.py),
[mapping start](../test/workflows/mapping_navigation/test_enable_slam_lifecycle.py),
[localization and shutdown](../test/workflows/mapping_navigation/test_mapping_runtime_lifecycle.py),
[saved-map protection](../test/workflows/mapping_navigation/test_map_protection.py).

Teaching and revisiting: [waypoint capture and save](../test/workflows/mapping_navigation/test_waypoint_save_request.py),
[landmark capture and save](../test/workflows/mapping_navigation/test_landmark_save_request.py),
[independent waypoint names and tag selection](../test/workflows/mapping_navigation/test_tag_selection_dropdowns.py),
[active-map admission](../test/workflows/mapping_navigation/test_waypoint_active_map.py).

Localization evidence: [recovery](../test/workflows/mapping_navigation/test_landmark_recovery.py),
[refinement and persistence](../test/workflows/mapping_navigation/test_landmark_refinement_integration.py),
[operator feedback](../test/workflows/mapping_navigation/test_landmark_feedback.py).

### 08 Sensor configuration — 5 use cases

Define a probe and geometry, choose channels, switch probes or select the bare
hand, connect a head to the micro-ROS agent, and edit or retire a mount. Reopen
the definition and verify transform, units, channels and geometry. Pending
selection must remain distinct from confirmed attachment. Check offline and
mismatched-head feedback; inspect endpoint reveal/copy controls and reconnect.

Automated: [mount import and draft preservation](../test/workflows/sensors_recording/test_sensor_transform_import_ui.py),
[create, edit and delete controls](../test/workflows/sensors_recording/test_sensor_ui_layout.py),
[geometry upload and persistence](../test/workflows/sensors_recording/test_sensor_geometry_transport.py),
[attachment and geometry](../test/workflows/sensors_recording/test_sensor_attachment_geometry.py),
[confirmation feedback](../test/workflows/sensors_recording/test_sensor_status_presentation.py),
[head connection feedback](../test/workflows/sensors_recording/test_sensor_head_connection_ui.py).

Detailed owners: [registry](../test/workflows/sensors_recording/test_sensor_registry_creation.py),
[attachment transport](../test/workflows/sensors_recording/test_sensor_attachment_client.py),
[head connection](../test/workflows/sensors_recording/test_sensor_head_connection.py).

### 09 Objects and routine preparation — 10 use cases

Select a routine; create an object and tagged routine; assign and clear its map
and waypoint; navigate there; save base position and height; save the shared safe
arm pose; return to each saved pose; start, resume and abort setup; delete a
routine and an object. Verify persistence after reopening and independence of
other objects/routines. Changing selection during pending work must not apply a
late result to the newly selected routine.

Automated: [definition controls](../test/workflows/point_teaching/test_inspection_definition_management_rework.py),
[saved map and waypoint assignment](../test/workflows/mapping_navigation/test_routine_navigation_setup.py),
[routine navigation](../test/workflows/mapping_navigation/test_routine_navigation_commands.py),
[setup concurrency](../test/workflows/point_teaching/test_probe_setup_concurrency.py).

### 10 Point creation and refinement — 7 use cases

Create surface-relative and fully custom points; teach/edit an ordered path;
fine-adjust and inspect alignment; save and retract; pause/resume/retry; leave
unsaved and exercise failed-retraction feedback. Check the saved geometry and
path after reopening. Orientation changes must preserve unrelated candidate
state. A save request must not be presented as completed retraction; failed or
cancelled motion must not leave the UI claiming the candidate was reached.

Automated: [RGB-D teaching through saved revisit targets](../test/workflows/point_teaching/test_teach_and_revisit.py),
[custom workflow](../test/workflows/point_teaching/test_custom_probe_workflow.py),
[path authoring and persistence](../test/workflows/point_teaching/test_pre_approach_path.py),
[path controls and approval feedback](../test/workflows/point_teaching/test_pre_approach_path_ui.py),
[surface completion and save admission](../test/workflows/point_teaching/test_probe_surface_navigation.py),
[preview lifecycle](../test/workflows/point_teaching/test_probe_setup_client_preview_lifecycle.py),
[save, retract and recover](../test/workflows/point_teaching/test_async_probe_workflows.py).
Detailed setup transitions remain in [the coordinator tests](../test/workflows/point_teaching/test_probe_setup_coordinator.py).

### 11 Saved point execution — 4 use cases

Position a saved surface point without recording, do the same for a custom
point, execute and record, then delete a point. Repeat a visit after repositioning
Spot and check object-relative targeting using a fresh observation. Compare
success, cancellation, lost reference and recording failure. Queue a second
point and verify ordering and the association of feedback with the right point.

Automated: [three-point playback through measurement files](../test/workflows/inspection_execution/test_inspection_measurement_workflow.py),
[execution, recording and return sequence](../test/workflows/inspection_execution/test_saved_probe_execution.py),
[live geometry](../test/workflows/inspection_execution/test_saved_probe_motion_live_geometry.py),
[saved-point queue](../test/workflows/inspection_execution/test_saved_probe_queue.py).
Detailed execution and failure matrices remain in [the execution tests](../test/workflows/inspection_execution/test_execute_probe_point.py).

### 12 Measurement recording — 3 use cases

Capture a manual measurement, inspect a rejected start, and find samples from
successful and partial attempts. Start/Stop text and active appearance must
follow recording state. The folder control must open the configured root.
Verify object, routine, point (or manual context), head and channel identity
against the files. Distinguish acquisition timestamps from receipt timestamps,
physical samples from geometry-only data, and gaps from empty channels.

Automated: [three-point measurement identity and failed attempts](../test/workflows/inspection_execution/test_inspection_measurement_workflow.py),
[recording controls](../test/workflows/sensors_recording/test_sensor_acquisition_controls.py),
[acquisition and durable results](../test/workflows/sensors_recording/test_sensor_acquisition_coordinator.py),
[recording sources](../test/workflows/sensors_recording/test_measurement_recording_sources.py),
[measurement storage](../test/workflows/sensors_recording/test_measurement_repository.py).

### 13 Command recording and playback — 7 use cases

Capture a sequence, replace it, temporarily exclude actions, configure retries,
configure continuation past a failed group, play it, then delete it. Check the
saved order and selected policy after reopening. Rejected actions must not be
recorded as executed commands. On failure, verify the retry limit, recovery
prerequisite and skipped group; cancellation must not start the next command.

Automated: [three-point playback, retry and stop gates](../test/workflows/inspection_execution/test_inspection_measurement_workflow.py),
[record and play back](../test/workflows/inspection_execution/test_semantic_record_manager.py),
[recording persistence](../test/workflows/inspection_execution/test_recording_repository.py),
[command lifecycle](../test/workflows/planning_safety/test_command_lifecycle_consumers.py),
[recovery and skip](../test/workflows/inspection_execution/test_collision_recording_skip.py).

### 14 Settings — 6 use cases

Set startup/manual defaults, endpoint accuracy and correction counts, force and
approach parameters, observation/tag options, and navigation/planner limits;
apply, discard and reset edits. Check units, bounds, saved values after restart
and the restart notice. Invalid saves must preserve the previous file. Editing
one tab must preserve other settings; resetting must restore inherited defaults.

Automated: [basic settings](../test/workflows/operator_control/test_basic_settings.py),
[advanced settings](../test/workflows/operator_control/test_advanced_settings.py),
[persistence](../test/workflows/operator_control/test_settings_persistence.py).

### 15 Installation and diagnostics — 3 use cases

Install/check a workstation, start a configured session, and trace a failed
command, recording or interrupted shutdown. Follow the README prerequisites in
a fresh supported environment for installation evidence. Locate a failure's
request and result in logs and its partial recording if one exists. On shutdown,
verify that outstanding work is accounted for and owned processes/resources end.

Automated: [installation](../test/workflows/runtime/test_workspace_install.py),
[shutdown reconciliation](../test/workflows/runtime/test_shutdown_reconciliation.py),
[shutdown during dispatch](../test/workflows/runtime/test_runner_dispatch_shutdown.py).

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

### Observed software evidence

| Question | Exact pytest node ID | Observed result | Established behavior | Remaining physical evidence |
| --- | --- | --- | --- | --- |
| RQ1, teaching and revisiting | [`test/workflows/point_teaching/test_teach_and_revisit.py::test_rgbd_point_is_refined_saved_and_revisited_from_new_robot_poses`](../test/workflows/point_teaching/test_teach_and_revisit.py) | Pass, 2026-12-04 | A stored synthetic RGB-D reference produces the independently calculated pose; refinement dispatch and real TF approval preserve it through disk reload, a map-to-odometry change alone, a changed robot observation alone, and both together. Probe-to-hand conversion uses the rotated, offset mount. | Achieved physical position/orientation, repeatability, calibration error and navigation/localization under real map conditions. |

Read this scenario in order: known plane/pixel and mount, observed teaching pose,
refinement command, approval, saved point, then three revisit conditions. Expected
coordinates and rotations use analytic geometry and independent NumPy/SciPy
calculations. ROS subscription callbacks, TF, geometry, repositories, command
translation and target resolution run locally; physical movement completion is
scripted. The supplied reference-camera pose is a fixture input, so this scenario
does not validate the live capture synchronization workflow.

Surface points store an approved aligned approach and requested surface distance.
Their final approach uses live sensing; the calculated draft endpoint is not a
promise of achieved placement. The scenario changes map-to-odometry TF and the
live object observation independently and together. This target path uses the
object tag in the robot frame, so map-only changes must leave its calculated
target unchanged. This establishes frame independence, not successful
relocalization or physical accuracy after map updates; workflow 07 has separate
map behavior checks. Native MoveIt collision planning is separate from this
geometry scenario.

Reproduce the scenario from the package root:

```bash
source ../../install/local_setup.bash
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q \
  test/workflows/point_teaching/test_teach_and_revisit.py::test_rgbd_point_is_refined_saved_and_revisited_from_new_robot_poses
```

Teach-and-revisit run source: commit `23fee1d3dd7a989638acfe1b60cac1365d4a4082`.
The full offline command above passed
**5,359 tests**, with no failures or skips, in **166.23 seconds** on 2026-12-04.
It reported 9,467 NumPy matrix warnings. Against the recorded baseline of 5,358
passing tests, this adds **one case and 236 test lines**, including its fixture;
existing tests and production code are unchanged. Temporary fault probes also
confirmed failures for a wrong approval frame, a missing refinement translation,
a wrongly framed saved target, an ignored mount offset and an omitted dispatch.
Those fault injections are not part of the retained suite.

### Three-point playback and measurement evidence

The following four cases passed targeted checks on 2026-12-04. Read the saved
custom points A/B/C, the injected outcome at B, the command/status sequence, then
the reopened metadata and JSONL files. The real playback, command transport and
controller, subscriber/manager, `ExecuteProbePoint`, execution API, acquisition
coordinator and repositories run together. Hardware outcomes, sensor-head replies,
ROS delivery and time are scripted.

| Scenario / question | Exact pytest node ID | Expected and observed result |
| --- | --- | --- |
| Success — RQ3 | [`test/workflows/inspection_execution/test_inspection_measurement_workflow.py::test_three_point_playback_preserves_measurement_identity_and_stop_gates[success]`](../test/workflows/inspection_execution/test_inspection_measurement_workflow.py) | A, B and C each have one complete recording with the correct point, head/revision, sample value and source/receipt timestamps. |
| Acquisition retry — RQ3/RQ4 | [`test/workflows/inspection_execution/test_inspection_measurement_workflow.py::test_three_point_playback_preserves_measurement_identity_and_stop_gates[acquisition-retry]`](../test/workflows/inspection_execution/test_inspection_measurement_workflow.py) | B retains one failed attempt, retries acquisition once and writes a separate complete attempt; C also completes. Playback does not repeat the compound point command. |
| Confirmed skip — RQ3/RQ4 | [`test/workflows/inspection_execution/test_inspection_measurement_workflow.py::test_three_point_playback_preserves_measurement_identity_and_stop_gates[confirmed-skip]`](../test/workflows/inspection_execution/test_inspection_measurement_workflow.py) | B remains obstructed after one retry. Confirmed stop and recovery permit skipping B; only A and C have complete measurement files. |
| Unconfirmed stop — RQ4 | [`test/workflows/inspection_execution/test_inspection_measurement_workflow.py::test_three_point_playback_preserves_measurement_identity_and_stop_gates[unconfirmed-stop]`](../test/workflows/inspection_execution/test_inspection_measurement_workflow.py) | B remains owned with unknown outcome, no recovery or C dispatch follows, and only A has a measurement file. |

These are shared evidence for workflows 11, 12 and 13. Synthetic sample values
identify the producing visit; they establish attribution, not sensor repeatability.
`complete` means recording finalized; it does not certify sample coverage or
placement. For magnetic-head trials, assess the intended magnetic channel,
timestamps/gaps and placement evidence separately; an optional empty channel
does not by itself invalidate the magnetic data.
Stopped recording sources and old requests are fenced. The initial check exposed
an old-packet defect: B could finish with both an A-stamped sample and its fresh
sample. Physical head channels now require a positive source timestamp between
actual source activation and receipt. Late A packets injected during B/C do not
satisfy readiness and do not enter their files; fresh packets complete normally.

This policy uses the existing `/sensors/<active_sensor_id>/` physical-channel
classification. The current head firmware synchronizes epoch time with the
micro-ROS agent; physical sensor publishers must share the recorder's ROS clock.
Missing, zero, pre-activation and future stamps are rejected with deduplicated
diagnostics. Auxiliary streams keep their existing timestamp behavior. The
cutoff is captured separately from the unique recording ID timestamp, so a valid
new capture is accepted even when storage identity has advanced beyond ROS time.
A rewind below activation closes the acceptance window until time catches up;
this does not identify arbitrary clock epochs or guarantee freshness under clock
resets. Process-session startup and real physical execution remain separate.

Boundary checks are
`test/workflows/sensors_recording/test_measurement_recording_sources.py::test_physical_samples_require_current_capture_time_not_storage_identity`
and
`test/workflows/sensors_recording/test_sensor_acquisition_coordinator.py::test_failed_attempt_is_finalized_and_retry_creates_separate_recording[rewound-clock]`.
The focused acquisition/execution run passed 176 cases. Temporary mutations that
disabled the timestamp gate or used the unique recording ID as the cutoff both
failed the relevant assertions.

Reproduce the four cases with:

```bash
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q \
  test/workflows/inspection_execution/test_inspection_measurement_workflow.py
```

Three-point run source: base commit
`33f5b39` (before the freshness fix). The full offline command above passed **5,363 tests**,
with no failures or skips, in **166.09 seconds** on 2026-12-04; it reported
9,467 NumPy matrix warnings. Against the prior `23fee1d` baseline of 5,359 tests,
that step added **four cases and 338 test lines**, including boundary helpers.
The later freshness change updates production and the related source fixtures.

Four temporary fault probes each made the new check fail: wrong point identity,
early acquisition stop, false idle confirmation and accepting data after source
stop. These mutations and the old-packet input probe are not retained tests.
Local run artifacts are `/tmp/inspection-measurement-offline.log`,
`/tmp/inspection-measurement-offline.xml` and
`/tmp/inspection-measurement-evidence.json`. The formerly failing stale-packet input is now retained directly in the A/B/C
scenario, so reproducing the current protection needs no temporary script.

### Precision arrival and recording evidence — RQ1/RQ3

One saved custom point connects command preparation, ROS conversion, real target
geometry, the arm executor's measured-pose verification, `ExecuteProbePoint`,
acquisition and storage. Low-level motion always reports success; independent TF
observations supply the achieved pose. ROS delivery, time, SDK actions, force
baseline and physical samples are scripted. This is not a MoveIt planning check.

| Exact pytest node ID | Expected and observed result |
| --- | --- |
| `test/workflows/inspection_execution/test_precision_measurement_admission.py::test_saved_precision_arrival_gates_measurement[within-tolerance]` | A 4 mm position error and .009 rad orientation error satisfy the saved 5 mm/.01 rad limits. Acquisition starts and finishes; reopened metadata identifies the point and reports a nonzero magnetic sample count. |
| `test/workflows/inspection_execution/test_precision_measurement_admission.py::test_saved_precision_arrival_gates_measurement[wrong-position]` | A persistent 12 mm error fails precision verification; no head enable request or measurement file is produced. |
| `test/workflows/inspection_execution/test_precision_measurement_admission.py::test_saved_precision_arrival_gates_measurement[wrong-orientation]` | Position is correct but a persistent .02 rad orientation error exceeds the saved .01 rad limit. Verification fails; no head enable request or measurement file is produced. |
| `test/workflows/inspection_execution/test_precision_measurement_admission.py::test_saved_precision_arrival_gates_measurement[retry-within-tolerance]` | Acquisition fails after an accepted arrival. Confirmed stop, checkpoint recovery and renewed final precision movement permit a successful retry; failed and complete recordings remain distinct. |
| `test/workflows/inspection_execution/test_precision_measurement_admission.py::test_saved_precision_arrival_gates_measurement[retry-wrong-position]` | Recovery succeeds with an 8 mm error relative to the saved target, but renewed precision verification fails. There is no second head enable request; only the failed first recording exists. |
| `test/workflows/inspection_execution/test_precision_measurement_admission.py::test_saved_precision_arrival_gates_measurement[retry-wrong-orientation]` | Recovery succeeds with a .018 rad error relative to the saved target, but renewed precision verification fails. There is no second head enable request; only the failed first recording exists. |

Retry cases initially arrive 4 mm/.009 rad from the saved target. The rejected
retry poses satisfy even the saved tolerances relative to that achieved checkpoint,
so tightening checkpoint recovery alone would not protect the measurement target.
Precision-enabled custom points now replay the final saved object-relative motion
before recording again, resolving against the current tag. Ordinary and surface
point retries retain their existing policy. Recovery history retains one reached
checkpoint per forward leg, including after a successful replay.

The saved orientation limit now reaches precision-enabled aligned/custom paths
and the surface observation return target. This can tighten or loosen the former
generic 2° default. Existing saved-command tests verify transport into executable
commands; no new interface or measurement-quality flag was added.

Precision is opt-in. Ordinary tag motion accepts one correction's reported
success without another endpoint check. This evidence establishes agreement
with the observed pose at arrival, not physical accuracy or continuous pose
validity during recording. Surface-distance completion has its own policy.
Keep November hardware results tied to their tested configuration.

After sourcing the workspace, reproduce with:

```bash
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q \
  test/workflows/inspection_execution/test_precision_measurement_admission.py
```

All six cases passed. Temporary fault probes
that bypassed pose verification or restored the generic orientation limit failed
the acquisition assertions. Substituting the achieved checkpoint as the retry
target or duplicating its history entry also failed; no mutations are retained.

### Native planning evidence — RQ2

Exact node ID:
[`test/workflows/planning_safety/test_native_moveit_planning.py::test_native_arm_plan_rejects_goal_blocked_only_by_attached_sensor_head`](../test/workflows/planning_safety/test_native_moveit_planning.py).

Observed result: **1 passed in 14.82 seconds** on 2026-12-04 with MoveIt 2.5.10,
OMPL 1.7.0 and FCL 0.7.0. A temporary mutation that removed the obstacle only
before native planning was detected by the expected rejection assertion.

This opt-in case loads the installed Spot URDF/SRDF, initial joints, position
limits and OMPL configuration. The production attachment builder supplies a
closed synthetic head mesh. A native arm joint-space plan must reach its target;
returned path states must retain the head, and ten subdivisions of each edge
are checked for joint limits and collisions. Every model collision shape must
load successfully. A box at the goal blocks the head while the start remains
valid. The same goal without the head is clear, and native planning must reject
the blocked goal. Removing the box must restore a valid plan.

This verifies actual OMPL/FCL behavior for that synthetic arm scene. It does not
exercise inverse kinematics, live occupancy updates, the ROS planning service,
trajectory execution, continuous collision freedom or achieved physical
placement. Clear-scene planning and a blocked goal do not demonstrate a detour
around an obstacle on an otherwise reachable path. Passive leg/body contacts in the installed initial configuration are
outside the arm planning group. The test starts no driver, action client or
`move_group`; its local node uses localhost-only domain 173 and disables parameter
services/events and rosout. Compilation and native execution use bounded child
processes and temporary files. Requires installed MoveIt development libraries,
`spot_moveit_config`, `spot_description`, CMake and a C++ compiler; omission of the
opt-in flag reports a skip, not a pass.

The existing adapter check
[`test/workflows/planning_safety/test_moveit_sensor_head_planning.py::test_head_is_applied_and_verified_before_and_after_planning[False]`](../test/workflows/planning_safety/test_moveit_sensor_head_planning.py)
separately verifies that attachment acknowledgement and readback gate trajectory
release. Its trajectory response is injected. Together these two checks cover
adapter ownership and native planning, without claiming one end-to-end live robot
execution.

### Full-system evidence beyond the four research questions

The thesis title also includes operator preparation and feedback. These existing
nodes remain part of the full run; the focused additions do not replace them.

| Behavior | Exact pytest node ID |
| --- | --- |
| Manual arm command, completion and cancellation | `test/workflows/operator_control/test_manual_movement_dispatch.py::test_manual_move_uses_shared_executor_through_completion_and_cancel[arm-relative]` |
| Base arrival and stationary feedback | `test/workflows/operator_control/test_base_walking_completion.py::test_walk_waits_for_arrival_then_stand_and_new_stationary_feedback` |
| UI controls follow confirmed posture | `test/workflows/operator_control/test_posture_toggle.py::test_both_buttons_follow_feedback_and_recheck_before_dispatch` |
| Map/navigation runtime owns completion | `test/workflows/mapping_navigation/test_navigation_setup_coordinator.py::test_runtime_observation_is_authoritative_over_command_success` |
| Custom waypoint uses post-click localization and TF | `test/workflows/mapping_navigation/test_waypoint_save_request.py::test_waypoint_action_saves_current_tf_after_delayed_post_click_localization[localization]` |
| Requested versus confirmed localization feedback | `test/workflows/mapping_navigation/test_landmark_feedback.py::test_qt_handoff_renders_distinct_requested_and_confirmed_outcomes` |

### Final verification record

The final implementation, including the precision follow-up, is commit
`18c4dd2`; the report-only commit that follows does not change code. Completed
checkpoints:

| Commit | Change |
| --- | --- |
| `23fee1d` | Earlier RGB-D teaching, refinement, approval, storage and revisit check. |
| `33f5b39` | Four A/B/C execution-to-file scenarios. |
| `13b918e` | Independent map-only, robot-only and combined revisit frame variations. |
| `e02d165` | Physical sample timestamp gate, late-packet workflow assertions and clock boundaries. |
| `97e852c` | Native OMPL/FCL clear, head-blocked and restored planning check. |
| `ef36639` | Honor the saved orientation tolerance through precision command transport. |
| `3a752f6` | Three precision-arrival cases connected to recording admission. |
| `1f877ed` | Replace two source-format ownership checks with an assertion in the existing startup test. |
| `08b8770` | Recheck the saved precision target before acquisition retry; reuse the workflow fixture. |
| `18c4dd2` | Give the shared execution test double its normal precision default. |

Reproduce the final run from the package root:

```bash
source ../../install/local_setup.bash
FAULT_DETECTOR_RUN_NATIVE_MOVEIT=1 QT_QPA_PLATFORM=offscreen python3 -m pytest \
  -p no:rerunfailures -q test \
  --ignore="test/generated tests/test_preview_executor_responsiveness.py" \
  --junitxml=/tmp/precision-retry-offline.xml
python3 ci/run_pure_tests.py -q
```

Full offline result on 2026-12-04: **5,378 passed in 173.96 seconds**, with zero
failures, errors or skips and 9,467 warnings, mostly about NumPy matrices. This is
**19 more cases** than `23fee1d` (5,359) and **20 more** than `03bc7f2` (5,358). All exact node IDs
listed above were matched to passing JUnit results, including the native case.
Pure result: **601 passed in 4.68 seconds**.
The separate ROS preview-responsiveness integration test is excluded by the
command above; this report does not claim that it ran. Native planning is
explicitly enabled, so its result is not an implicit skip.

Relative to the reviewed `2f39d4f` revision, retry coverage and ownership cleanup
remove **12 net test-source lines** and add **nine production lines**. Three
workflow parameter cases replace two brittle source-inspection cases, using
existing fixtures. Together, the two precision follow-ups add **162 net
test-source lines and 11 production lines** relative to `69111d2`.

Compared with `23fee1d`, this completion adds **841 net test-source lines**
(including the native C++/CMake helper) and **32 net production lines**. Compared
with the organized-suite baseline `03bc7f2`, the full verification plan adds
**1,077 net test-source lines**; that includes the earlier 236-line teaching test.
This work fills cross-owner and native-planner gaps; it does not reduce the
remaining regression suite or claim that every existing test is minimal.

The native run uses installed `spot_moveit_config` commit
`75c167591187a293555cde3c73e26295e6c80ac2` with MoveIt 2.5.10, OMPL 1.7.0 and
FCL 0.7.0. Initial model hashes are retained in
`/tmp/thesis-verification-evidence.json`. The follow-up manifest and output are
`/tmp/precision-retry-evidence.json`, `/tmp/precision-retry-offline.log`
and the JUnit file named above.

These software results verify the named behavior under controlled inputs. Pair
them with existing demonstrations and measurement records for achieved placement
across visits/map changes, sensor repeatability and gaps, cluttered-operation
outcomes and duration, and recovery completeness/time/operator interventions.
The teaching, custom-point execution and native planning scenarios are
complementary checks, not one physical mission. No experimental outcome is
inferred from a passing software assertion.

## Keeping the suite small and readable

- Keep a case when it protects a distinct outcome, boundary, interaction or
  regression relevant to the workflows above. Fewer cases is not itself a goal.
- Give each detailed rule an owner. Parser tests own invalid-data matrices;
  UI tests own representative rejection, draft preservation and feedback.
  Keep extra layers when they expose a distinct wiring or lifecycle risk.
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


## Behavior ownership decisions

This review removed or relocated checks only after identifying the retained
observable behavior. These are the main decisions, rather than a claim that
every remaining case is minimal:

| Behavior | Owning check and change |
| --- | --- |
| Visible tag selection | [Navigation controls](../test/workflows/mapping_navigation/test_tag_selection_dropdowns.py) exercise refresh, preserved selection, disappearing tags and dispatch; three isolated dropdown checks were removed. |
| Waypoint observations acquired before Save | [Capture through the API and repository](../test/workflows/mapping_navigation/test_waypoint_save_request.py) retains rejection; the repeated source-only scenario was removed. |
| Recording format | [Repository and codec tests](../test/workflows/inspection_execution/test_recording_repository.py) own serialization, including four cases moved out of the ROS recorder suite. |
| Invalid mount data | [Parser tests](../test/workflows/sensors_recording/test_sensor_head_import.py) own the error variants; [import UI](../test/workflows/sensors_recording/test_sensor_transform_import_ui.py) owns a representative corrupt package, unchanged draft and visible error. |
| Sensor transport resources | [Constructed clients](../test/workflows/sensors_recording/test_sensor_ui_clients.py) check actual message/service types and cleanup, replacing redundant source-text checks. |
| Saved mount view | [Upload, save and reload](../test/workflows/sensors_recording/test_sensor_geometry_transport.py) checks decoded values, replacing an isolated fake-message example. |
| Motion speed and planning | Actual duration and angular-speed checks replace selector-identity and variable-name checks. Planner rejection now starts through the public executor method; scene gates remain without an exact full service transcript. |
| Point editing and saving | Existing button, approval and path-save workflows retain direction, feedback and persisted values. Exact page-count/caption checks and a save test whose name overstated atomicity were removed. |

Large command/acquisition and execution fixtures still control specific callback
orders and stop evidence. Replacing those requires proving that the smaller
replacement detects the same distinct failures; their size alone is not a
reason to delete them. Physical accuracy, force response and usability remain
manual/experimental checks as described above.
