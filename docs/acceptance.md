# Acceptance scenarios

`scripts/acceptance` runs the real system in Gazebo and checks it from outside, through its public topics and
commands. Each group starts its own stack with a separate ROS domain, Gazebo partition and data folder, so it does
not disturb a running SentinelX.

```bash
source install/setup.bash && scripts/acceptance
```

Run selected groups by name, for example `scripts/acceptance safety battery`. Use `--jobs 2` to run two at a time
if the computer has capacity: each stack needs about four CPU threads. Results and logs go to `runs/acceptance/`.

| Group | What it does |
| --- | --- |
| `launch` | Topic rates, no motion at startup, single velocity publisher, AMCL accuracy, goal refusal, cancellation, click-to-navigate |
| `ready` | Nobody sets a position: the robot must be ready by itself after the launch and after loading a map |
| `odometry` | Many turns. Compares wheels with gyro, and wheels alone, with the truth |
| `safety` | E-stop, reset, pause, resume, manual dead-man, frozen sensor bridge, killed arbiter |
| `localization` | Kills AMCL during a patrol |
| `nav2_crash` | Kills the Nav2 controller during a patrol |
| `handoff` | Setting limits, operator waypoint, keepout drawn across the route |
| `modes` | Nav2 to the PID baseline and back |
| `yellow`, `red`, `tagged` | Detect, take over, approach, photograph, resume, and recognise the same prop on the next lap |
| `pair` | Two props at once: hazard first, two separate incidents |
| `lost` | Takes the prop away during the approach |
| `persist` | Stops everything and starts again on the same data |
| `blocked`, `blocked_pid` | Aisle fully blocked: both stacks must find another way |
| `cart` | Three goals past a moving cart. The cart does not stop for the robot. Each contact lists the robot's speed and command |
| `pushed` | The robot is moved 0.5 to 0.9 m while standing, in manual drive, on the way home and while docking. It must correct its position and dock |
| `battery` | Low battery, return, optical docking, charging, resume |
| `bumper` | Drops a crate on the robot to prove that contacts are counted |

Mapping is checked separately because it takes about five minutes:

```bash
source install/setup.bash && scripts/acceptance survey explore
```

One more group loads two warehouses one after the other, `compact` and then `rooms`. It checks that Gazebo shows the right racks, and
that the robot explores, saves, loads and then checks every checkpoint. The script itself has not been run yet:

```bash
source install/setup.bash && scripts/acceptance inspect
```

Simulator truth is used only to score results, such as position error and time to rest.
