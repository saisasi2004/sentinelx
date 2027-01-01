# Architecture

SentinelX runs one differential-drive robot in one simulated warehouse at a time. Autonomy uses only the robot's own
sensors. Simulator truth goes to one evaluation node, and nothing that node publishes is read by autonomy.

## Processes and data flow

```mermaid
flowchart LR
  subgraph Gazebo Harmonic
    world[Warehouse, props, TurtleBot3 Waffle Pi]
    drive[/drive, DiffDrive/]
    truth[/dynamic_pose and contact sensors/]
  end
  world -- scan, odom, camera, imu, tf --> bridge[ros_gz_bridge]
  bridge --> vision[vision\nOpenCV and ArUco]
  bridge --> slam[slam_toolbox\nmapping mode]
  bridge --> amcl[map_server and AMCL\nnav2 mode]
  amcl --> nav2[Nav2\nA*, pure pursuit, behaviours]
  slam --> nav2
  vision -- detections --> mission[mission\nstate machine]
  nav2 <-- NavigateToPose --> mission
  nav2 -- cmd_vel/nav2 --> safety
  mission -- cmd_vel/patrol, tracking,\ndock, recovery, manual --> safety[safety\narbiter]
  mission -- active controller --> safety
  bridge -- scan, odom --> safety
  safety == /cmd_vel ==> bridge
  bridge == /cmd_vel ==> watchdog[drive_watchdog\nGazebo side]
  watchdog ==> drive
  mission --> db[(SQLite and evidence)]
  truth --> evaluation[evaluation]
  evaluation --> db
  db --> web[web\nFastAPI]
  mission --> web
  web <-- WebSocket --> browser[Command Center]
```

| Process | File | Responsibility |
| --- | --- | --- |
| `session` | `sentinelx/session.py` | Runs all the others. Ends them and starts them again when another warehouse is loaded |
| `mission` | `sentinelx/mission.py` | State machine, investigation, docking, records. Starts and supervises Nav2 |
| `safety` | `sentinelx/safety.py`, `control.py` | Chooses one controller, checks every command, and is the only `/cmd_vel` publisher |
| `drive_watchdog` | `bin/drive_watchdog` | Stops the wheels from the Gazebo side if `/cmd_vel` is silent for 0.28 s |
| `vision` | `sentinelx/vision.py` | Coloured props and ArUco markers, confirmed over consecutive frames |
| `evaluation` | `sentinelx/evaluation.py` | Compares the robot with simulator truth, counts contacts. Output is for people only |
| `clock` | `bin/clock` | `/clock` at 100 Hz instead of every physics step |
| `mapping_scan` | `bin/mapping_scan` | Reports out-of-range rays as free space for SLAM. Mapping mode only |
| `web` | `sentinelx/web.py` | HTTP, WebSocket and static files on `127.0.0.1` |

The project has two ROS packages: `sentinelx_interfaces` (messages, service, action) and `sentinelx_bringup`
(everything else). The specification suggested about 13 packages. The modules keep that separation, but separate
packages would each have held one short Python file and the same dependencies.

## Who owns what

| Resource | Only owner |
| --- | --- |
| `/cmd_vel` | `safety` |
| `map → odom` | AMCL in `nav2` mode, SLAM Toolbox in `mapping` mode, nobody in `pid_baseline` mode |
| `odom → base_footprint` | Gazebo DiffDrive |
| Nav2 goal | `mission`. A new goal waits until Nav2 confirms the previous one has ended |
| Incident records | `mission` creates them, `web` only changes their status |

There is no extended Kalman filter: wheel odometry is the only odometry source. The IMU is bridged and displayed
but not fused.

## State machine

```mermaid
stateDiagram-v2
  [*] --> INITIALIZING
  INITIALIZING --> LOCALIZING: nav2
  INITIALIZING --> MAPPING: mapping
  INITIALIZING --> IDLE: pid_baseline
  LOCALIZING --> IDLE: AMCL converged
  MAPPING --> SURVEY
  MAPPING --> EXPLORING
  SURVEY --> MAPPING: checkpoints done
  EXPLORING --> MAPPING: no frontier left
  IDLE --> PATROLLING: start
  IDLE --> NAVIGATING: goal
  IDLE --> MANUAL
  PATROLLING --> INVESTIGATING: confirmed detection
  INVESTIGATING --> REPORTING: centred or timed out
  REPORTING --> PATROLLING: evidence stored
  PATROLLING --> REPORTING: blocked corridor
  REPORTING --> RECOVERY: after a blockage
  RECOVERY --> PATROLLING
  PATROLLING --> RETURNING_TO_BASE: low battery or recall
  RETURNING_TO_BASE --> DOCKING: staged
  DOCKING --> CHARGING: marker 49 at 0.8 m
  DOCKING --> RETURNING_TO_BASE: position corrected
  CHARGING --> PATROLLING: recharged, patrol was interrupted
  CHARGING --> IDLE: recharged
  PATROLLING --> MISSION_COMPLETE
  NAVIGATING --> MISSION_COMPLETE
  MANUAL --> PAUSED: exit
  PAUSED --> PATROLLING: resume
  PAUSED --> IDLE: initial pose set
```

Every change of controller passes through `RESUMING`, which waits until the Nav2 goal has ended, the robot is at
rest, and the arbiter has no active source. Any moving state goes to `PAUSED` on operator stop, E-stop or lasting
sensor loss, and to `FAULT` when a limit is exceeded. A patrol keeps its run and checkpoint through `PAUSED`.

## Safety chain

Each layer works without the ones above it.

1. **Controller**: Nav2 costmaps, or the PID route graph, plan around known obstacles.
2. **Arbiter** at 25 Hz: accepts only the controller named by the mission, and only if its command is younger than
   0.32 s. It requires a fresh scan, odometry, clock and pose, all under 0.55 s old in wall time. It limits speed
   and how fast turns build up, stops at the front clearance, rejects commands whose swept body outline would touch a LiDAR return, and refuses
   to go deeper into keepouts.
   When driving on is unsafe but the requested turn on the spot is clear, only the turn passes, so the robot can turn
   away from a corner.
3. **Drive watchdog** on the Gazebo side: stops the wheels if the arbiter or the bridge dies.

If Nav2 stops outside the goal tolerance, or gives up within 0.5 m of the goal, the mission asks for the same goal again,
at most twice, and then reports a fault.

E-stop is latched in the arbiter. Reset needs healthy sensors and never restarts motion. Resume is a separate request.

## Changing the warehouse

`sentinelx.launch.py` starts only `session`, which runs `stack.launch.py` as a child. The command `environment` makes the
mission check the name against the files that exist and write it to a private temporary file. `session` sees it, stops every
process of its own stack and starts it again with the new file, in mapping mode. It recognises its processes by an
environment variable, so it never touches another simulation. A browser can only send a name from the list, not a path.

`sentinelx/inspection.py` then runs the steps *explore, save, load, find the position, check* through the same commands and checks as an
operator. See [maps and warehouses](maps.md).

## Restarts

If Nav2 hangs or dies, the mission pauses and restarts that process group, at most three times in a row. This is
needed in practice: FastDDS sometimes drops a lifecycle response at startup, which leaves the Nav2 lifecycle
manager waiting forever.

## Perception and incidents

Coloured props are found by hue, size and fill, and markers by ArUco `DICT_4X4_50`. A detection counts after three
consistent frames. Its *quality* is a contour or marker shape score, not a probability. Marker range comes from its
known size. Coloured props have no known size, so their range comes from the LiDAR returns at the same bearing.

Incidents match an open record by marker ID, or by kind and map position within 0.45 m. Blockages have no
position of their own and match by where the robot stood. A match adds a sighting and a photograph to the history.
