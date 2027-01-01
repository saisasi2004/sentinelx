# SentinelX

SentinelX is a simulated warehouse inspection robot. It maps a warehouse, patrols the racks, investigates
what its camera finds, records evidence, and recharges. A local web page, the Command Center, shows and controls it.

![Mission Control during a simulated patrol](docs/images/mission-control.png)

**Simulation only.** It has never run on real hardware, and its safety logic is not certified for it.

| Part | Used here |
| --- | --- |
| Robot and simulator | TurtleBot3 Waffle Pi in Gazebo Harmonic, ROS 2 Jazzy, Ubuntu 24.04 |
| Mapping and localization | SLAM Toolbox, AMCL |
| Navigation | Nav2, and a custom PID route follower as the baseline |
| Perception | OpenCV colour detection and ArUco markers |
| Safety | One arbiter is the only publisher of `/cmd_vel`, with LiDAR, keepout and dead-man checks |
| Records and interface | SQLite, FastAPI, plain HTML, CSS and JavaScript |

**New here? Read the [user guide with pictures](docs/USER.md).**

## Install

You need ROS 2 Jazzy, Gazebo Harmonic and a GPU that Gazebo can render with. Check what is missing:

```bash
scripts/check
```

It prints the `apt` command for any missing packages. Then install the Python web packages into `.deps/` and build:

```bash
scripts/dependencies
```

```bash
scripts/build
```

## Run

```bash
source install/setup.bash && ros2 launch sentinelx_bringup sentinelx.launch.py
```

Gazebo and RViz open in their own windows, and the Command Center is at <http://127.0.0.1:8080>. The packaged map `west`
loads by itself.

There are five warehouses: `west`, `compact`, `rooms`, `islands` and `corner`. Load another one in **Mapping**, *Environment*,
or start with it. Gazebo changes to it, the robot explores it, saves the map and then checks every checkpoint:

```bash
source install/setup.bash && ros2 launch sentinelx_bringup sentinelx.launch.py environment:=compact
```

This part is new. `compact` has been tried from start to end, the other new ones not yet, see the [test report](docs/test-report.md#not-run).

Each window has a flag. Both are `true` unless you change them:

```bash
source install/setup.bash && ros2 launch sentinelx_bringup sentinelx.launch.py gazebo:=true rviz:=false
```

Closing a window does not stop the simulation. Without them (`gazebo:=false rviz:=false`) the simulation runs faster on
a slow computer. Press Ctrl+C in the terminal to stop everything.

To drive the robot:

1. Wait until the state at the top right is *Idle*. The robot sets its start position by itself.
2. In **Mission Control**, choose *Start patrol*.
3. To give it something to find, choose *Pause*, then *End mission*. Open **Diagnostics**, apply the scenario `yellow` or
   `pair`, and start the patrol again.

You can also use RViz: *2D Pose Estimate* sets the position and *2D Goal Pose* sends the robot somewhere. To compare with
the baseline, launch with `navigation_mode:=pid_baseline`. To make your own map, launch with `navigation_mode:=mapping` and see
[maps](docs/maps.md).

## Test

| Command | Checks | Time |
| --- | --- | --- |
| `scripts/test` | Unit tests through `colcon test` | Under a minute |
| `scripts/check live` | Topic rates and the single velocity publisher of a running stack | 10 s |
| `scripts/acceptance` | The full system in Gazebo, one isolated stack per group | 1 to 4 minutes per group |
| `scripts/benchmark` | Nav2 and PID patrols with equal scenarios and seeds | About 4 minutes per run |
| `scripts/report` | Writes the saved results into the test report and benchmark page | 1 s |

See the [test report](docs/test-report.md) for what passed, what did not, and what was not tested.

## Documentation

- [Architecture, state machine and safety chain](docs/architecture.md)
- [Topics, commands, launch arguments, settings and web API](docs/reference.md)
- [Warehouses, adding your own, map lifecycle, waypoints and keepouts](docs/maps.md)
- [Tuning](docs/tuning.md)
- [Benchmark method and results](docs/benchmark.md)
- [Command Center](docs/command-center.md)
- [Acceptance scenarios and how to repeat them](docs/acceptance.md)
- [Limitations and troubleshooting](docs/limitations.md)
- [Progress log](docs/progress.md)

## Licence

Apache-2.0. See [third-party notices](THIRD_PARTY_NOTICES.md), including why an original warehouse replaces the
Clearpath one.
