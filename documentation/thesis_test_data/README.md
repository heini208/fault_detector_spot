# Experimental data for the Spot inspection thesis

The identifiers below follow the hardware test protocol in Appendix B. The [video index](videos.md) lists the YouTube recordings, their durations and the relevant passages. V35 compares lateral arm movements and V36 compares the stairwell maps. The [earlier verification report](previous_project.md) uses its own video numbers.

## Finding a test

| Test | Records |
| --- | --- |
| D1–D3, station setup and replay | [Demo-room waypoints and landmark](maps/DEMO_ROOM_MAP.json), [taught objects and probe points](objects/), [probe position checks](figures/04_custom_point_validity.pdf) and [station measurements](visits.csv) |
| D4, motor rig | [Taught motor paths](objects/Motor_test/object.yaml), [recorded visits](measurements/Motor_test/Motor_monitoring/) and [upper motor, blocked on visit 2](measurements/Motor_test/Motor_monitoring/upper_motor/2026-11-16/2026-11-16T22-16-45.583767811Z/) |
| D5 and S1–S6, sensor operation | [Sensor configurations and meshes](sensors/), [BMM150 probe](sensors/bmm150_probe.yaml), [application settings](basic_settings.yaml) and [acquisition records](measurements/) |
| U1–U10 and ST1–ST2, interface and software stop | [Software revisions, driver and verification record](software.md) and [tag observations](observations/tag_diagnostics.html) |
| C1–C6, command recording and playback | [Saved command sequences](recordings/), including [retry](recordings/recording_feature_relative_retry.json), [skip](recordings/recording_feature_relative_skip.json) and [combined recovery](recordings/test_skip_retry_combination.json) |
| M1–M9, mapping and navigation | [Map inventory](maps/inventory.csv), [stairwell extension](maps/staircase_map_extension_test.json), [mapping and localization observations](observations/mapping_and_accuracy.html) and [map overview](figures/09_nine_saved_maps.pdf) |
| A1, waypoint arrivals | [Floor marks and ruler photographs](figures/16_hardware_and_floor_marks.pdf) and [arrival measurements](observations/mapping_and_accuracy.html#waypoint-accuracy) |
| A2, whiteboard | [Physical observations](observations/mapping_and_accuracy.html#whiteboard), [setup](figures/07_whiteboard_tests.pdf), [taught points](objects/accuracy_test/object.yaml) and [twelve contact holds](measurements/accuracy_test/contact_test/1/) |
| P1–P2, arm paths | [Arm comparison V35](videos.md#comparisons), [force observations](observations/arm_force_notes.html) and [supplementary motion traces](figures/14_lateral_arm_motion.pdf) |
| R1–R2, contact and recovery | [Obstacle setup](objects/collision_test/object.yaml), [command outcomes](telemetry/arm_outcomes.csv), [terminal events](telemetry/terminal_events.jsonl) and [force traces](figures/13_force_traces.pdf) |

Open the HTML files locally to view the observations and the [interactive map viewer](figures/spot_3d_viewer.html). The [figures](figures/) directory also includes supporting plots from development trials.

## Station visits and sensor readings

The [visit index](visits.csv) lists 78 acquisition records in start-time order. Each `record` gives the directory relative to this page. Its metadata identifies the sensor, attachment revision, start time and completion state. The sample counts in the index are the actual row counts. Of the 78 records, 74 are complete, three were cancelled and one manual acquisition still has state `recording`. That last record contains 379 geometry rows although its metadata reports zero. It is excluded from the completed inspections.

The four-station replay on 16 November 2026 ran from the first pillar measurement at 22:20 UTC through the upper motor at 22:37 UTC. The station names below link to the saved commands. The JSON files in [recordings](recordings/) contain commands for Spot. All videos are linked in the [index](videos.md).

| Sequence | Probe points in order | Magnetic samples | Geometry samples |
| --- | --- | ---: | ---: |
| [Pillar](recordings/pillar_monitoring.json) | Middle, top | 96 | 102 |
| [Conveyor](recordings/conveyor_belt_monitoring.json) | Left, right | 153 | 162 |
| [Plant](recordings/plant_monitoring.json) | Bottom left, bottom right, top row | 146 | 153 |
| [Motor rig](recordings/motor_monitoring.json) | Lower motor, upper motor | 96 | 102 |
| **Nine visits** | | **491** | **519** |

The 15 magnetic recordings checked in S5 and S6 include the nine above, four earlier motor measurements and two later pillar measurements. Together they contain 783 magnetic samples and 826 geometry samples. For D4, order the magnetic recordings of each motor separately by time. Both motors were off on the first visit. The upper motor was blocked on the second visit, and its third visit fell outside the saved position tolerance.

Each line of `hal_topic.jsonl` contains a magnetic field sample in tesla. The corresponding `spot_geometry.jsonl` contains poses in metres and orientations as quaternions. Use the timestamps to compare the two streams. Their sampling rates differ. Each of the twelve whiteboard holds contains 51 geometry samples. The [base and probe plot](figures/17_base_and_probe_separation.pdf) compares the median positions in the object frame for all 66 pairs of holds. The physical contact measurements come from the pen marks.

## Mapping and arm telemetry

The mapping exports retain the data used for the figures and counts. The full RTAB-Map databases and their backup copies are omitted.

- The [map inventory](maps/inventory.csv) gives the grid origin, resolution in metres, dimensions and source database for each of nine maps. The [occupancy file](maps/occupancy.npz) contains one signed 8-bit NumPy array per map name. Unknown cells have value −1, free cells 0 and occupied cells 100.
- The [pose table](maps/poses.csv) identifies each node, session and frame. The twelve transform values are the first three rows of a homogeneous transform, in row order, with translations in metres. The [link table](maps/links.csv) lists directed edges. Count each pair of nodes only once when comparing sessions.
- For M2, select `staircase_map_extension_test`. The two sessions contain 36 and 56 poses, with 37 distinct node pairs linking the sessions. The [obstacle samples](maps/staircase_obstacles.npz) pair each `node_id` with a `local_xyz_m` position. Apply that node's optimized pose to express the position in the map frame. The side-by-side comparison in V36 concerns M1.
- The [outcomes table](telemetry/arm_outcomes.csv) and [event records](telemetry/terminal_events.jsonl) contain the same 1,482 terminal events in row order. The table gives the source log and line for each event. Among these events, 35 commands ended in contact on 16 and 17 November. The interval runs from the software stop request to confirmation. The time of physical standstill was not measured.
