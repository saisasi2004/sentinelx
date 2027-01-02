# Maps and warehouses

## Warehouses

A warehouse is one file. `config/facility.yaml` is West 01, and every file in `config/environments/` is another one. The
Gazebo world, the plan in the Command Center, the racks with their markers and the checkpoints all come from it.

Loading one in the Command Center starts Gazebo and the robot software again, because odometry cannot be set back to zero and
a map has to begin at the robot's start. Then the mission gives itself the usual commands, one after the other:

1. **Explore** the unknown warehouse with live SLAM. One round lasts up to 360 s. If checkpoints are still unseen then, up to two
   more rounds follow.
2. **Save** the map under the next free name, for example `rooms-1`.
3. **Load** it, which starts AMCL.
4. **Find the position.** The robot has not moved since step 1, so its last SLAM position is the start for AMCL.
5. **Check** every checkpoint that is free and reachable on that map. The others are named and skipped.

A fault, an emergency stop or a command of the operator ends the sequence, and the page shows the step and the reason. During
step 5 the normal patrol buttons apply.

### Add your own

Copy `config/environments/compact.yaml`, change it, run `scripts/build` and start SentinelX again. The file name is the name to
load. A file with a mistake is refused, and the list shows the reason.

| Key | Meaning |
| --- | --- |
| `id`, `name`, `about` | `id` must be unique, because saved maps belong to it. The others are shown on the page |
| `bounds` | Outer walls as `[west, south, east, north]` in metres |
| `spawn`, `dock` | Keep `[0, 0, 0]` and `[-1.32, 0, 0]`, with free floor between and around them |
| `walls` | Inner walls or blocks as rectangles. Leave doorways at least 1 m wide |
| `racks` | Up to eight, `R01` to `R08`: centre, and the heading of the marked side in degrees. Use 0, 90, 180 or -90 |
| `checkpoints` | Where the robot stops for each rack, with the heading towards it. About 1 m in front of the marker |
| `route` | Order of the checkpoints |
| `nodes`, `lanes` | Places and the straight lanes between them, for the guided survey and the PID baseline. `C0` in front of the dock is required |
| `survey` | Places of the guided survey, in order |
| `zones`, `sign` | Floor areas. `Restricted` is required, and `sign` is the place of its marker 40 |
| `scenarios` | Places of the test objects. Leave out those that do not fit |

`facility.yaml` is older and describes its lanes with `aisles`, `crossings` and `outer_x` instead.

## Map lifecycle

1. **Start mapping.** Launch with `navigation_mode:=mapping`, or choose Mapping in the Command Center while the
   robot is at the survey origin `[0, 0, 0]`. The map frame is anchored there.
2. **Drive.** *Guided survey* follows seven checkpoints around the aisles. *Explore* drives to the nearest useful
   frontier with Nav2, for up to 360 s. *Manual* also works. Exploration ends when no reachable frontier is left.
3. **Save.** Choose a new revision name. The map image, its metadata and the SLAM pose graph are written to a
   temporary folder, validated, and then renamed in one step. An existing revision is never overwritten.
4. **Load.** Choose the revision in the Command Center, and the robot keeps its position. AMCL must converge before any
   goal is accepted.

Each `revision.json` holds the facility geometry the map was made in. A revision is refused if the racks, walls,
zones, dock or markers have changed since. Routes and test scenarios can change freely. Labels are kept separately.

`scripts/calibrate <revision folder>` compares a map with the known rack faces. It is an offline quality check
and uses surveyed positions, so the robot never runs it.

## Waypoints, keepouts and route

The site editor draws waypoints and keepouts on a loaded map and sets the patrol order. They are saved per revision in
`data_dir/sites/`. Keepouts take effect in three places: the Nav2 costmaps, goal validation, and the safety
arbiter. In the costmaps the zone is solid, the next 0.36 m is
very costly, and the cost fades out at 0.75 m. Operator waypoints work only with Nav2, because the PID baseline follows the surveyed route graph.

## Three SLAM choices

- **Trust in the odometry.** Since the gyro was added, the odometry is more exact than a single scan match. SLAM therefore has to
  have a good reason to move away from it (`distance_variance_penalty` 0.04, `angle_variance_penalty` 0.03). Its largest error while
  exploring was 0.03 to 0.09 m in three runs, against 0.11 to 0.25 m in three runs with the earlier values 0.08 and 0.15.
- **Out-of-range rays.** SLAM Toolbox ignores rays that hit nothing within 3.5 m, which left unknown stripes along
  the aisle centres and made some checkpoints unreachable. `mapping_scan` reports them just beyond the SLAM range,
  so they clear space without adding obstacles.
- **Loop closing is off.** The rack rows look the same from most places, and a wrong loop closure would damage the
  map. Scan matching alone was accurate enough here, see the [test report](test-report.md). A larger building
  would need loop closing.
