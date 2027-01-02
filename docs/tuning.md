# Tuning

## PID

The custom PID is used by the PID baseline, the guided survey, target tracking and docking. Nav2 uses its own
regulated pure pursuit controller.

| Loop | P | I | D | Output limit |
| --- | --- | --- | --- | --- |
| Distance to waypoint | 0.8 (`linear_kp`) | 0.025 | 0.05 | `speed_limit`, 0.20 m/s |
| Heading | 1.8 (`angular_kp`) | 0.015 | 0.07 | 0.65 rad/s |
| Target bearing (tracking, dock) | 1.4 | 0.01 | 0.06 | 0.58 rad/s |

The derivative is filtered with a 0.09 s time constant. The integral is limited to ±1 and stops growing while the output is
saturated. Forward speed falls to zero as the heading error reaches 0.55 rad, and acceleration is limited to
0.45 m/s² and 1 rad/s². With 2 rad/s² the wheels slipped at every turn start, and the odometry heading was
0.2 rad wrong after two turns.

To tune, set the integral and derivative to zero, raise P until the robot overshoots, reduce it by about a third, add D to remove
the overshoot, and add I only if an offset remains. The two P gains are in the Command Center. The others
are in `sentinelx/control.py`.

In narrow gaps the PID baseline also steers towards the middle. When a LiDAR return is within 0.40 m to one side, it adds
`1.6 × (left gap − right gap)` to the heading, at most 0.35 rad. If the arbiter stops it beside
a corner, it turns on the spot towards the free side, at most six times per leg. Without this, odometry drift stops it between racks.

## Wheels and gyro

The values are at the top of `sentinelx/odometry.py`. They were chosen with a made-up robot in the unit tests, and the offset rules with six recorded drives.

| Value | Setting | Why |
| --- | --- | --- |
| `STALE` | 0.15 s | Seven missed gyro samples. Then the wheels take over |
| `REST`, `LEARN` | 0.5 s, 20 s | The offset is learned only while the wheels stand still, as an average. Only what the gyro reports beyond the wheels counts, because a goal ends with a slow creep that looks like rest |
| `SURE` | 4 | The offset is used once it is four times larger than its own uncertainty. Before that it would mostly be noise |
| `MAX_BIAS` | 0.02 rad/s | Faster than this at rest is a push, not an offset |
| `SLIP`, `CLEAR` | 0.08 rad, 0.03 rad | Starts and ends a disagreement. Two limits, so that one slip counts once |

## Nav2 settings that matter here

| Setting | Value | Why |
| --- | --- | --- |
| `obstacle_layer.scan.max_obstacle_height` | 2.0 | Nav2's default for a source is 0, which silently discards every LiDAR return |
| `FollowPath.stateful` | false | It latches "position reached". After a small AMCL correction the robot then turned but never drove the last centimetres, and waited 18 s for a recovery |
| `FollowPath.max_angular_accel`, `rotate_to_heading_angular_vel` | 1.0 rad/s², 0.65 rad/s | Below the arbiter's turn ramp, so the wheels do not slide |
| `FollowPath.max_robot_pose_search_dist` | -1 (whole path) | By default the controller looks for the robot only on the first 1.5 m of a path. When Nav2 resent a path after a stop, it found nothing and every recovery failed |
| Behaviour tree | Replan only when the path is invalid | Replanning every second makes the robot hesitate near goals |
| `xy_goal_tolerance`, `yaw_goal_tolerance` | 0.12 m, 0.13 rad | Close enough to see the rack marker |
| `inflation_radius` | 0.56 m | Keeps paths near the aisle centre while 0.66 m cross aisles stay usable |
| `desired_linear_vel` | 0.20 m/s | Same as the arbiter limit, so the arbiter rarely has to scale commands |

## Safety

The arbiter ramps every commanded turn, 1.2 rad/s² up and 1.5 rad/s² down, whoever asks for it. Without the ramp the robot
slid at the start and end of turns, and Nav2's odometry was 0.6 to 0.8 m wrong after a patrol instead of about 0.1 m.
E-stop, obstacle, keepout, expired-command and lost-sensor stops skip the ramp and take effect at once.

`stop_clearance` can be raised but never set below 0.40 m. The arbiter adds a distance for reaction time
and braking: `0.16 v + v² / 1.6`. It also simulates the body outline, with 4 cm padding, for 1.2 s ahead.

## Position check

AMCL follows the wheels, so it cannot notice that something pushed the robot. In Nav2 mode `location.py` therefore
compares the LiDAR with the map twice a second and sends AMCL a new position if needed. The limits were chosen with 400
simulated scans on the map `west`, half of them in the aisles, with up to two unknown objects close to the robot.

| Limit | Value | Reason |
| --- | --- | --- |
| Good match | 80 % of returns within 0.15 m of a mapped obstacle | The scan recorded after a real push had 62 %, and 100 % at the true position |
| Poor matches before a search | 3 in a row, not while turning | One bad scan is not enough |
| Search area | 1.6 m and 0.5 rad around the believed position | A search of the whole map found wrong places, because the two halves look alike |
| Accepted place | 85 % match, at least 20 points better than now, and clearly better than any other place | A new object near the robot must not cause a correction |
| Position given up | 20 % of returns seen through mapped walls, and no better place | At the right position this was never above 5 % |

In those scans, pushes of 0.4 to 1.4 m without objects around were corrected in 92 of 115 cases and never to a wrong
place. The others were left alone or reported as lost.
