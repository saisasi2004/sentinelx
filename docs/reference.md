# Reference

## Launch arguments

`ros2 launch sentinelx_bringup sentinelx.launch.py name:=value`

| Argument | Default | Meaning |
| --- | --- | --- |
| `environment` | `west` | Warehouse: `west`, `compact`, `rooms`, `islands` or `corner`. Without a `revision` of its own, any other than `west` is explored first and then checked |
| `explore` | `false` | Explore first and then check the checkpoints, also in `west` |
| `locate` | `true` | Gives AMCL the position by itself when it is certain: the launch pose, or the place the robot had before another map was loaded |
| `gyro` | `true` | `false` takes the turning from the wheels too, to compare |
| `navigation_mode` | `nav2` | `nav2`, `mapping` or `pid_baseline`. Falls back to `mapping` if there is no saved map |
| `revision` | `west` | Map revision to load |
| `map` | empty | Alternative to `revision`: the path of a registered `map.yaml` |
| `scenario` | `clear` | `clear`, `yellow`, `red`, `tagged`, `pair`, `blocked` or `cart`. `islands` has no `blocked`, `corner` has no `cart` |
| `seed` | `7` | Moves the scenario prop by up to 8 cm and seeds Gazebo noise |
| `x`, `y`, `yaw` | `0` | Spawn pose. Mapping requires the origin |
| `gazebo` | `true` | Opens the Gazebo window. The simulator itself always runs |
| `rviz` | `true` | Opens RViz with the map, costmap, paths, LiDAR and camera |
| `web`, `port` | `true`, `8080` | Command Center on `127.0.0.1` |
| `world` | `west` | `west` generates the chosen warehouse. Otherwise the path of an SDF file |
| `config` | `facility.yaml` | Path of your own site description, instead of `environment` |
| `data_dir` | `~/.local/share/sentinelx` | Database, evidence, maps and settings |
| `frontier` | `true` | Allows frontier exploration in mapping mode |

## Command service

`/sentinel/command` (`sentinelx_interfaces/srv/Command`) takes a command name and JSON arguments.
`/sentinel/emergency` has the same type and accepts only `estop` and `reset`.

```bash
scripts/command start '{"loop": true}'
```

| Command | Arguments | Allowed when |
| --- | --- | --- |
| `start` | `route`, `loop`, `test` | Stopped, localized, camera fresh. `test` marks a benchmark run |
| `pause`, `cancel` | | Always. `cancel` also ends the run |
| `resume` | | An interrupted patrol exists |
| `home` | | Stopped or patrolling |
| `goal` | `pose: [x, y, yaw]`, or `waypoint` in the PID baseline | Stopped, and the pose is free, known and permitted |
| `manual`, `drive` | `v` up to 0.16 m/s, `w` up to 0.75 rad/s | Stopped, then repeated at least every 0.32 s |
| `initial` | `pose` | Stopped, `nav2` mode |
| `mode` | `mode`, `revision` | Stopped. Mapping and the PID baseline require the origin |
| `environment` | `name` | Stopped, and started with `sentinelx.launch.py`. Ends this simulation and starts the named warehouse |
| `inspect` | | Stopped, mapping mode. Explore, save, load, find the position, patrol |
| `survey`, `explore`, `save` | `revision` for `save` | Mapping mode |
| `scenario` | `kind`, `seed` | Stopped |
| `configure` | Any of the settings below | Stopped |
| `site` | `waypoints`, `keepouts`, `route` | Stopped, `nav2` mode, no open run |
| `label` | `revision`, `label` | Stopped |
| `low_battery` | | Stopped. Sets the simulated charge just below its limit |

The action `/sentinel/patrol` (`sentinelx_interfaces/action/Patrol`) runs a patrol with feedback and cancellation.

## Topics

| Topic | Type | Publisher |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | `safety` only |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz goal, received by `mission`, which checks it like the `goal` command |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | `mission`, or RViz, for AMCL |
| `/sentinel/cmd_vel/{nav2,patrol,tracking,dock,recovery,manual}` | `geometry_msgs/Twist` | Candidate commands, checked by `safety` |
| `/sentinel/state` | `MissionState` | `mission`, 14 Hz |
| `/sentinel/safety` | `SafetyStatus` | `safety`, 25 Hz |
| `/sentinel/navigation`, `/sentinel/metrics`, `/sentinel/battery` | `NavigationStatus`, `MissionMetrics`, `sensor_msgs/BatteryState` | `mission`, 2 Hz |
| `/odom`, and the transform `odom → base_footprint` | `nav_msgs/Odometry` | `odometry`, from wheels and gyro |
| `/sentinel/odometry` | `OdometryStatus` | `odometry`, 5 Hz. How well wheels and gyro agree |
| `/sentinel/localization`, `/sentinel/mapping` | `LocalizationStatus`, `MappingStatus` | `mission` |
| `/sentinel/detections` | `DetectionArray` | `vision`, per processed frame |
| `/sentinel/raw`, `/sentinel/annotated` | `sensor_msgs/CompressedImage` | `vision` |
| `/sentinel/incidents` | `Incident` | `mission`, when an incident is new |
| `/sentinel/trajectory`, `/sentinel/markers` | `nav_msgs/Path`, `visualization_msgs/MarkerArray` | `mission` |
| `/sentinel/settings` | `std_msgs/String`, latched JSON | `mission`. Consumers validate it again |
| `/sentinel/mask`, `/sentinel/filter_info` | `OccupancyGrid`, `CostmapFilterInfo`, latched | `mission`, for the Nav2 keepout filter |
| `/sentinel/benchmark` | `BenchmarkMetrics` | `mission`, during test runs |
| `/sentinel/evaluation` | `EvaluationStatus` | `evaluation`. Derived from simulator truth. `touches_json` lists each contact with the robot's speed just before it |
| `/sentinel/scan_mapping` | `sensor_msgs/LaserScan` | `mapping_scan`, mapping mode |
| `/scan`, `/wheel_odom`, `/imu`, `/joint_states`, `/camera/image_raw`, `/camera/camera_info`, `/contacts` | Standard types | Gazebo bridge |
| `/map`, `/amcl_pose`, `/plan`, `/local_plan`, `/global_costmap/costmap`, `/local_costmap/costmap` | Standard types | SLAM Toolbox, AMCL and Nav2 |

## Settings

Editable in the Command Center while the robot is stopped. Every consumer clamps them to these limits, and the
values are stored in `data_dir/settings.json`.

| Setting | Default | Range | Effect |
| --- | --- | --- | --- |
| `speed_limit` | 0.2 m/s | 0.08 to 0.2 | Final forward speed cap applied by the safety arbiter to every controller |
| `linear_kp` | 0.8 1/s | 0.2 to 1.6 | Proportional gain on distance for the custom PID |
| `angular_kp` | 1.8 1/s | 0.6 to 3.0 | Proportional gain on heading for the custom PID |
| `position_tolerance` | 0.1 m | 0.06 to 0.2 | PID waypoint radius. Nav2 tolerances are fixed in nav.yaml |
| `heading_tolerance` | 0.11 rad | 0.05 to 0.25 | PID final heading error |
| `stop_clearance` | 0.4 m | 0.4 to 0.7 | LiDAR front stop distance before speed compensation. Cannot go below 0.40 m |
| `release_clearance` | 0.5 m | 0.5 to 0.9 | Distance that must be exceeded before motion resumes |
| `standoff` | 0.88 m | 0.7 to 1.0 | Distance at which an approach ends |
| `investigation_timeout` | 15 s | 8 to 30 | Time allowed for an approach beyond the expected travel time. Then a remote observation is recorded |
| `min_area` | 450 px² | 250 to 3000 | Smallest colored contour accepted as a prop |
| `battery_low` | 0.2 fraction | 0.12 to 0.5 | Simulated charge that triggers a return to base |
| `battery_resume` | 0.9 fraction | 0.55 to 1.0 | Simulated charge that ends charging |

Change the limits themselves in `config/parameters.yaml`. Nav2, AMCL and SLAM parameters are in `config/nav.yaml`
and `config/slam.yaml`. See [tuning](tuning.md).

## Web API

All requests must use the host `127.0.0.1` or `localhost`. WebSocket and POST requests must also come from the same origin.

| Request | Returns |
| --- | --- |
| `GET /api/config` | Facility, graph, maps, environments and parameter limits |
| `GET /api/grid/{map,global,local}` | Map or costmap cells |
| `GET /api/camera/{raw,annotated}` | Latest JPEG |
| `GET /api/image/{id}.jpg` | Evidence photograph |
| `GET /api/records/{incidents,runs}` | Records. Filter incidents by field, and add `format=csv` for CSV |
| `GET /api/history/{id}` | One incident's sightings and status changes |
| `POST /api/incidents/{id}/{ACKNOWLEDGED,RESOLVED}` | Updated incident. Needs the header `x-sentinel: local` |
| `GET /api/summary?scenario=` | Benchmark statistics by mode |
| `WS /ws` | Telemetry, and commands as `{"id", "command", "args"}` |

## Data directory

| Path | Contents |
| --- | --- |
| `sentinel.db` | SQLite: `incidents`, `history`, `runs`, `evaluations` |
| `evidence/` | Original JPEG frames |
| `maps/<revision>/` | `map.pgm`, `map.yaml`, `revision.json` |
| `sites/<revision>.json` | Operator waypoints, keepouts and route for that map |
| `settings.json`, `labels.json` | Settings and map labels |
