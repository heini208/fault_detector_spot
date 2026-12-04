# Thesis software verification

This directory contains the reviewed software evidence for the thesis: workflow
scenarios and the geometry, persistence, completion and safety contracts that
support their claims. UI checks live beside the behavior they expose. Each test
has one location even when it supports several research questions.

The [verification guide](../../documentation/testing.md) links the tests to all
15 thesis feature groups and their manual checks. Start with its named workflow
entry points, then inspect the supporting tests in the same group.

| Directory | Evidence to inspect | Thesis workflow groups |
| --- | --- | --- |
| [operator_control](operator_control/) | Manual arm/base/gripper commands, posture, measured completion, input validation, feedback and settings | 01, 04, 05, 06, 14 |
| [mapping_navigation](mapping_navigation/) | Map lifecycle, custom waypoints, landmark capture/recovery, localization quality, obstacle inputs and routine navigation | 07, 09 |
| [point_teaching](point_teaching/) | Objects/routines, surface/custom point creation, path editing, refinement, approval, save/reload and setup recovery | 09, 10 |
| [point_teaching/geometry](point_teaching/geometry/) | Independent coordinate, orientation and RGB-D expectations; live object identity and fresh/stable tag evidence | RQ1, supporting 06, 09–11 |
| [point_teaching/reference_capture](point_teaching/reference_capture/) | Camera selection, capture timing, reference validation, stored images and correct UI pixel selection | 10 |
| [inspection_execution](inspection_execution/) | Saved-point targeting, execution/return, playback through measurement files, retry/skip, queues and saved command identity | 09, 11, 12, 13 |
| [planning_safety](planning_safety/) | Planner integration, sensor-head geometry, collision policy, force guarding, live surface sensing and confirmed stops | 01, 02, 03, 06, 11 |
| [sensors_recording](sensors_recording/) | Mount configuration/confirmation, head feedback, acquisition, measurement identity, timestamps and actual files | 08, 12 |
| [runtime](runtime/) | Installation, cross-workflow admission, command delivery/liveness, shutdown and retained diagnostics | 01, 15 |

Research questions cross these groups. In particular:

- **RQ1:** start with [teach, save and revisit](point_teaching/test_teach_and_revisit.py),
  [known reference geometry](point_teaching/geometry/test_reference_candidate_surface_accuracy.py),
  [approval and persistence](point_teaching/test_pre_approach_path.py),
  [live saved targets](inspection_execution/test_saved_probe_motion_live_geometry.py)
  and [waypoint capture](mapping_navigation/test_waypoint_save_request.py).
- **RQ2:** start with [native OMPL/FCL planning](planning_safety/test_native_moveit_planning.py),
  [head-aware planning integration](planning_safety/test_moveit_sensor_head_planning.py),
  [guarded execution](planning_safety/test_guarded_arm_movement_executor.py)
  and [surface approach](planning_safety/test_probe_surface_approach.py).
- **RQ3:** start with [three-point playback through measurement files](inspection_execution/test_inspection_measurement_workflow.py),
  [precision arrival before recording](inspection_execution/test_precision_measurement_admission.py),
  [acquisition and finalization](sensors_recording/test_sensor_acquisition_coordinator.py),
  [recorded sources](sensors_recording/test_measurement_recording_sources.py)
  and [measurement files](sensors_recording/test_measurement_repository.py).
- **RQ4:** start with [three-point retry, skip and unconfirmed stop](inspection_execution/test_inspection_measurement_workflow.py),
  [saved execution and recovery](inspection_execution/test_saved_probe_execution.py),
  [retry and skip](inspection_execution/test_collision_recording_skip.py)
  and [stop ownership](planning_safety/test_latched_software_stop_owner.py).

From the package root, after sourcing the ROS workspace:

```bash
# All reviewed thesis software verification, including supporting contracts.
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q test/workflows

# One group, or replace this path with an individual file or pytest node ID.
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q \
  test/workflows/point_teaching/geometry
```

Shared fixtures and test data remain in `test/`. The full offline suite also
includes the infrastructure, protocol, cache and architecture checks in
[`generated tests`](../generated%20tests/README.md). The parent `conftest.py`
keeps helpers from those modules importable during workflow-only runs. The
pure-test runner retains its separate dependency restrictions across both groups.

The teach-and-revisit scenario connects synthetic RGB-D geometry, refinement,
approval, disk storage and live target resolution, with independent position and
orientation expectations. It includes a nontrivial sensor mount and two changed
robot poses, with map-to-odometry changes tested separately and together. Surface
points restore the aligned approach and request a live
surface distance; this check does not establish physical placement accuracy.

The three-point scenario connects real playback, command handling, saved-point
execution, acquisition and reopened measurement files for success, one acquisition
retry, confirmed skip and unconfirmed stop. Its exact node IDs and expected file
outcomes are in the [evidence table](../../documentation/testing.md#three-point-playback-and-measurement-evidence).
Synthetic sample values prove visit attribution, not repeatability. Stopped sources
and old requests are fenced. Physical head packets captured before the current
source activation cannot satisfy readiness or enter its measurement files. This
requires synchronized ROS timestamps; the verification guide states the clock
and auxiliary-stream limits.

The opt-in native planning case runs installed OMPL/FCL: a synthetic attached
head permits a clear joint-space plan, blocks a goal when an obstacle overlaps
the head, and permits planning again after removal. Set
`FAULT_DETECTOR_RUN_NATIVE_MOVEIT=1` to include it; it needs the installed robot
model/configuration, MoveIt development libraries and C++ build tools. It verifies
arm-group planning, not live perception, inverse kinematics or execution.

Hardware, transport, processes and time use controlled boundaries. Process-session
startup and real physical execution are separate from the three-point scenario.
These limits apply regardless of test directory.
