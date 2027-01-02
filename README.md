# SentinelX

[![CI](https://github.com/saisasi2004/sentinelx/actions/workflows/ci.yml/badge.svg)](https://github.com/saisasi2004/sentinelx/actions/workflows/ci.yml)
[![Licence: Apache-2.0](https://img.shields.io/badge/licence-Apache--2.0-blue)](LICENSE)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314e)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-f58113)
[![Contributions welcome](https://img.shields.io/badge/contributions-welcome-brightgreen)](CONTRIBUTING.md)

A simulated warehouse inspection robot. It maps a warehouse, patrols the racks, drives up to what its camera finds, records
evidence, and recharges. You control it from a local web page, the Command Center.

![Mission Control during a simulated patrol](docs/images/mission-control.png)

**Simulation only.** It has never run on real hardware, and its safety logic is not certified for it.

## What it does

- **Explores and maps** a warehouse by itself, saves the map, and then checks every checkpoint. Five warehouses are included.
- **Patrols** with Nav2, or with a custom PID route follower as the baseline. A [benchmark](docs/benchmark.md) compares the two.
- **Finds** coloured objects and ArUco markers, drives closer, takes photos and records an incident.
- **Stays safe:** one node is the only source of `/cmd_vel`. It checks every command against LiDAR, keepout zones and a dead-man
  switch.
- **Docks and recharges** with a simulated battery.
- **Runs locally.** No cloud, no account, no tracking. The web page loads nothing from the internet.

| Part | Used here |
| --- | --- |
| Robot and simulator | TurtleBot3 Waffle Pi in Gazebo Harmonic, ROS 2 Jazzy, Ubuntu 24.04 |
| Mapping and localization | SLAM Toolbox, AMCL, odometry from wheels and gyro |
| Navigation | Nav2, and a custom PID route follower as the baseline |
| Perception | OpenCV colour detection and ArUco markers |
| Records and interface | SQLite, FastAPI, plain HTML, CSS and JavaScript |

**New here? Read the [user guide with pictures](docs/USER.md).**

## Install

You need Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) with `ros-dev-tools`, and a
GPU that Gazebo can render with. Gazebo Harmonic and Nav2 are installed in the second step.

1. Get the code:

   ```bash
   git clone https://github.com/saisasi2004/sentinelx.git && cd sentinelx
   ```

2. Install the system packages. If `rosdep` was never used on this computer, run `sudo rosdep init` and `rosdep update` first:

   ```bash
   source /opt/ros/jazzy/setup.bash && rosdep install --from-paths src --ignore-src -y
   ```

3. Install the Python web packages. They go into the folder `.deps/`, not into your system:

   ```bash
   scripts/dependencies
   ```

4. Check that nothing is missing. It prints how to fix what it finds:

   ```bash
   scripts/check
   ```

5. Build:

   ```bash
   scripts/build
   ```

## Run

```bash
source install/setup.bash && ros2 launch sentinelx_bringup sentinelx.launch.py
```

Gazebo and RViz open in their own windows, and the Command Center is at <http://127.0.0.1:8080>.

1. Wait until the state at the top right is *Idle*. The robot sets its start position by itself.
2. In **Mission Control**, choose *Start patrol*.
3. To give it something to find, choose *Pause*, then *End mission*. Open **Diagnostics**, apply the scenario `yellow` or
   `pair`, and start the patrol again.

Press Ctrl+C in the terminal to stop everything.

### Options

| Add to the command | Effect |
| --- | --- |
| `environment:=compact` | Another warehouse: `west`, `compact`, `rooms`, `islands` or `corner`. The robot explores it, saves the map and checks every checkpoint. You can also choose it in **Mapping**, *Environment* |
| `gazebo:=false rviz:=false` | No windows. The simulation still runs, and faster on a slow computer |
| `navigation_mode:=pid_baseline` | The PID baseline instead of Nav2 |
| `navigation_mode:=mapping` | Make your own map, see [maps](docs/maps.md) |

Changing the warehouse is new. `compact` has been tried from start to end, `rooms`, `islands` and `corner` not yet, see the
[test report](docs/test-report.md#not-run). All options are in the [reference](docs/reference.md).

## Test

| Command | Checks | Time |
| --- | --- | --- |
| `scripts/lint` | Syntax, licence lines and links. Builds and starts nothing | A few seconds |
| `scripts/test` | Unit tests through `colcon test`. Needs `scripts/dependencies -r requirements-test.txt` once | Under a minute |
| `scripts/check live` | Topic rates and the single velocity publisher of a running stack | 10 s |
| `scripts/acceptance` | The full system in Gazebo, one isolated stack per group | 1 to 4 minutes per group |
| `scripts/benchmark` | Nav2 and PID patrols with equal scenarios and seeds | About 4 minutes per run |
| `scripts/report` | Writes the saved results into the test report and benchmark page | 1 s |

See the [test report](docs/test-report.md) for what passed, what did not, and what was not tested.

## Documentation

| Page | Content |
| --- | --- |
| [User guide](docs/USER.md) | How to use the app, step by step with pictures |
| [Architecture](docs/architecture.md) | Nodes, state machine and safety chain |
| [Reference](docs/reference.md) | Topics, commands, launch arguments, settings and web API |
| [Maps](docs/maps.md) | Warehouses, adding your own, map lifecycle, waypoints and keepouts |
| [Command Center](docs/command-center.md) | The web page and its security |
| [Tuning](docs/tuning.md) | PID and Nav2 values, and why |
| [Benchmark](docs/benchmark.md) | Method and results |
| [Acceptance](docs/acceptance.md) | Live checks and how to repeat them |
| [Limitations](docs/limitations.md) | What it cannot do, and troubleshooting |
| [Engineering notes](docs/engineering-notes.md) | Problems found in live runs, with causes and fixes |

## Contributing

Bug reports, ideas, new warehouses and code are welcome. Start with [CONTRIBUTING.md](CONTRIBUTING.md). Everybody follows the
[code of conduct](CODE_OF_CONDUCT.md). Report security problems [privately](SECURITY.md). For questions, see
[getting help](.github/SUPPORT.md). Changes are listed in the [changelog](CHANGELOG.md).

## Licence

SentinelX is published under the [Apache License 2.0](LICENSE). You may use, change and share it, also commercially, if you keep the
licence and the [notice](NOTICE). The robot model, icons and some default settings come from other projects and keep their own
licences, see [third-party notices](THIRD_PARTY_NOTICES.md).

To cite it, use *Cite this repository* on GitHub or [CITATION.cff](CITATION.cff).
