# Command execution and localization

The `bt_runner` executable composes two ROS 2 nodes in one process. Each node has
its own timer and default callback group. The tree ticks the three branches in
order on every cycle, including while a command is running.

```mermaid
flowchart TB
    UI[UI and setup coordinators] --> Controller[CommandController]
    Controller -->|ROS command requests| Input
    subgraph Process[bt_runner process]
        subgraph Tree[bt_runner · parallel root]
            Input[Command Input · CommandSubscriber] -->|ordered buffer| Exec[Command Execution · CommandManager, guards and actions]
            Exec -->|request and result| Output[Command Output · BufferStatusPublisher]
        end
        Exec --> Owners[Execution components and stop supervision]
        Exec --> Runtime[RTAB-Map and Nav2 runtime managers]
        Owners -->|idle and stop evidence| Gate[LocalizationInterlock]
        Runtime -->|pending operations| Gate
        Exec <-->|command admission| Gate
        Tags[TagStateSource and shared TF buffer] --> Owners
        Tags --> Recovery
        Runtime -->|map, mode and process| Recovery
        subgraph Localization[landmark_localization node]
            Estimates[LocalizationEstimates] --> Recovery[LandmarkRelocalizer]
        end
        Recovery <-->|correction admission| Gate
        Battery[BatteryMonitor]
    end
    Observation[tag_observation_node] -->|visible and usable tags| Tags
    TF[TF] --> Tags
    Maps[(MapRepository)] <--> Recovery
    RTAB[RTAB-Map] -->|/localization_pose and /info| Estimates
    Recovery -->|/initialpose| RTAB
    Recovery -->|status and events| UI
    Output -->|correlated ROS status| Controller
    Power[Spot power state] --> Battery -->|latched percentage| UI
```

## Admission and shutdown

The command manager reserves execution before dequeuing a command and releases
it after the command tree reports a terminal result. Every admission advances
a generation counter. A correction requires the same idle generation before
and after computation, fresh observations, stationary odometry, the same map
and runtime, and idle execution owners. An intervening command invalidates the
candidate even if it has already finished.

The interlock reserves publication under a lock and releases the lock before
calling ROS. Normal requests remain queued during publication and for the
configured steady-clock settling interval after it returns or raises. Emergency
cancellation bypasses both conditions. Software stop remains owned by the
execution components. No status topic grants permission to move.

The runner closes admission and drains both timers before teardown. A failed
supervision callback closes admission and propagates the error to the runner.
The settling interval does not confirm that RTAB-Map has processed a seed.
Validate scan delays and external pose resets on the deployed system.

## Recording frames

Standalone acquisition writes body, hand and probe poses in `odom`. The object
identifier is empty and both `object_pose_execution` and `probe_pose_object`
are JSON `null`. Probe-point execution supplies its own object pose and records
the relative probe pose. Existing files retain their original values, including
identity poses in older standalone recordings.
