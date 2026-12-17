# ROS 2 Tactical Packages (ROS 2 Jazzy)

A colcon workspace with three ROS 2 packages built for an applied "C++ for
Military Tech" course, shared publicly with the course's permission:

- **`antidrone_turret`** — decision logic for a simulated counter-FPV turret
- **`mission_explorer`** + **`payload_action`** — an autonomous robot that
  explores an unknown grid (trenches/bunkers), engages contacts it finds, and
  reports mission status

Both scenarios follow the same architectural rule used throughout the
course: **decision logic is pure C++, with no ROS dependency, and is unit
tested in isolation from the ROS node that wraps it.**

## `antidrone_turret`

Extends a starter package: a target-track publisher and a no-op actuator
driver were provided as a simulation harness (`target_track_simulation.hpp`,
`target_track_loader.hpp`, `actuator_model.hpp`, `target_track_publisher_node.cpp`,
`actuator_node.cpp`, the `tracks/*.csv` fixtures, and `test/provided_logic_test.cpp`
— included here so the package builds and runs standalone).

**My own work** is the control path: `turret_controller_node`,
`gimbal_driver_node`, `yaw_servo_driver_node`, the `GimbalCommand` /
`ServoCommand` / `TurretStatus` message types, and the pure-C++ decision
logic in `turret_decision.hpp` (+ `turret_decision_test.cpp`), which decides
when to track, lead, and fire based on the simulated target track.

```bash
ros2 launch antidrone_turret system.launch.py
```

## `mission_explorer` / `payload_action`

A robot-dog explores a hidden grid world of trenches/bunkers, deciding moves
via DFS, engaging contacts it discovers, and reporting status —
`mission_explorer` (map memory, contact tracking, DFS planner, ROS adapters)
and `payload_action` (serves the trigger action, publishes the result) are
two independent packages, deliberately split so the pure planning logic
(`MapMemory`, `ContactTracker`, `DfsPlanner`) has no ROS dependency and is
unit-tested on its own (see `mission_explorer/test/`).

These packages talk to `underground_world`, a simulation node **provided by
the course** (it owns the hidden map and publishes a local 3×3 scan around
the robot) — it is intentionally **not included** in this repository, so
this half of the workspace won't build/run standalone; it's shared here to
show the design and the unit-tested planning core. `bags/` contains the
recorded rosbags from the four required test scenarios
(`training_corridor`, `small_rooms`, `branching_trench`, `dead_end_bunker`),
each verified to reach `mission_result=SUCCESS` with 100% map coverage and
zero invalid moves/triggers — inspect with:

```bash
ros2 bag info bags/training_corridor
```

## Build

```bash
colcon build
source install/setup.bash
```

(`antidrone_turret` builds and runs standalone; `mission_explorer` /
`payload_action` will compile but need the course-provided
`underground_world` node alongside them to actually launch.)

## License

MIT - see [LICENSE](LICENSE). The provided simulation-harness files inside
`src/antidrone_turret/` remain the course's material, included here only to
keep that package buildable and runnable; they are noted above.

## Note on commit history

This repository was migrated from a private repository. The commit dates
approximate the period of the actual work on the project (June-September 2026,
as part of the "C++ for Military Tech" course) and are not exact timestamps.
