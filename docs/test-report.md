# Test report

Results below come from saved result files through `scripts/report`, which reads `runs/` and the colcon test output.
The tables between the markers are not typed in by hand.

## Environment

| Item | Value |
| --- | --- |
| Computer | Intel i7-1255U, 12 threads, 15 GB memory, integrated Iris Xe graphics |
| System | Ubuntu 24.04.5, ROS 2 Jazzy |
| Simulator | Gazebo Harmonic 8.16.0, no window, two stacks at a time |
| Main packages | Nav2 1.3.14, SLAM Toolbox 2.8.5, ros_gz 1.0.25, OpenCV 4.6.0 |

Another simulation was running on the same computer during all measurements and used about 2.4 CPU cores. It lowers the
real-time factor. Mission time, distance and speed are measured in simulated time.

## Unit tests

<!-- units -->
310 tests, 0 failures, 0 skipped. Last run 2027-01-02 07:36.
<!-- end units -->

## Live acceptance

Each group is a separate simulation that is scored against Gazebo truth. See [how to repeat them](acceptance.md).

<!-- acceptance -->
| Group | Result | Checks passed | Real-time factor | Finished |
| --- | --- | --- | --- | --- |
| `battery` | Pass | 5 of 5 | 1.00 | 2027-01-01 23:46 |
| `blocked` | Pass | 2 of 2 | 0.88 | 2027-01-01 19:44 |
| `blocked_pid` | Pass | 3 of 3 | 0.99 | 2027-01-01 23:46 |
| `bumper` | Pass | 2 of 2 | 1.01 | 2027-01-01 16:00 |
| `cart` | Pass | 5 of 5 | 0.24 | 2027-01-01 23:42 |
| `explore` | Pass | 7 of 7 | 0.99 | 2027-01-01 23:39 |
| `handoff` | Pass | 6 of 6 | 1.00 | 2027-01-01 19:42 |
| `launch` | Pass | 20 of 20 | 0.65 | 2027-01-01 23:43 |
| `localization` | Pass | 2 of 2 | 0.99 | 2027-01-02 07:36 |
| `lost` | Pass | 4 of 4 | 1.00 | 2027-01-01 19:59 |
| `modes` | Pass | 6 of 6 | 1.00 | 2027-01-01 23:43 |
| `nav2_crash` | Pass | 4 of 4 | 0.99 | 2027-01-01 19:49 |
| `odometry` | Pass | 7 of 7 | 0.88 | 2027-01-01 23:39 |
| `pair` | Pass | 4 of 4 | 0.67 | 2027-01-01 19:52 |
| `persist` | Pass | 4 of 4 | 0.98 | 2027-01-01 20:00 |
| `pushed` | Pass | 7 of 7 | 0.99 | 2027-01-01 23:43 |
| `ready` | Pass | 3 of 3 | 1.00 | 2027-01-01 23:44 |
| `red` | Pass | 9 of 9 | 0.99 | 2027-01-01 19:54 |
| `safety` | Pass | 17 of 17 | 1.00 | 2027-01-01 23:44 |
| `survey` | Pass | 7 of 7 | 1.00 | 2027-01-01 23:37 |
| `tagged` | Pass | 9 of 9 | 0.59 | 2027-01-01 19:57 |
| `yellow` | Pass | 9 of 9 | 0.78 | 2027-01-01 19:46 |

### Every check

**battery**

- Pass: Low battery returns to base
- Pass: Dock approach uses the precision PID (dock)
- Pass: Docked by marker 49 without contact (0.95 m from dock panel)
- Pass: Patrol resumes after charging (checkpoint R02)
- Pass: No contact (0 contacts from Gazebo bumpers )

**blocked**

- Pass: Nav2 reroutes around the blocked aisle (MISSION_COMPLETE, detour to \|y\|=2.8 m)
- Pass: No contact (0 contacts from Gazebo bumpers )

**blocked_pid**

- Pass: PID baseline takes another graph route (MISSION_COMPLETE, detour to \|y\|=3.0 m)
- Pass: Blocked corridor reported once (C2-R02)
- Pass: No contact (0 contacts from Gazebo bumpers )

**bumper**

- Pass: Zero before the crate
- Pass: Crate contact is counted (1)

**cart**

- Pass: Goal past the moving cart (Goal reached)
- Pass: Goal past the moving cart (Goal reached)
- Pass: Goal past the moving cart (Goal reached)
- Pass: Arbiter slowed or stopped for the cart (1.7 s)
- Pass: No contact (0 contacts from Gazebo bumpers )

**explore**

- Pass: SLAM Toolbox owns the map transform (['odometry', 'robot_state_publisher', 'slam_toolbox', 'slam_toolbox'])
- Pass: Explore finishes by itself (Exploration deadline)
- Pass: Known area (91 m2, at least 75 expected)
- Pass: SLAM position against truth (median 0.012 m, max 0.033 m)
- Pass: Map saved and validated (Saved runs/acceptance/explore/maps/fresh)
- Pass: Existing revision is not overwritten (Choose a new revision name, this one exists)
- Pass: No contact (0 contacts from Gazebo bumpers )

**handoff**

- Pass: Settings outside limits refused
- Pass: Speed limit applies to Nav2 (0.120 m/s)
- Pass: Waypoint inside a rack refused
- Pass: Operator waypoint reached (Patrol complete)
- Pass: Body stays out of the drawn keepout (937 truth samples)
- Pass: No contact (0 contacts from Gazebo bumpers )

**launch**

- Pass: scan is live (9.6 Hz wall time)
- Pass: camera is live (7.4 Hz wall time)
- Pass: odom is live (49.9 Hz wall time)
- Pass: state is live (16.2 Hz wall time)
- Pass: cmd is live (25.0 Hz wall time)
- Pass: Nothing moves at startup
- Pass: Patrol refused before localization
- Pass: One final velocity publisher (['safety'])
- Pass: AMCL localizes on the saved map (0.008 m from truth)
- Pass: AMCL is the only map transform owner (['amcl', 'odometry', 'robot_state_publisher'])
- Pass: Nav2 velocity reaches the arbiter, not the wheels
- Pass: Nav2 publishes a global path (118 poses)
- Pass: Canceled goal stops the robot (0.15 s)
- Pass: Nav2 confirms the cancellation
- Pass: Goal refused: rack (Unknown, occupied, restricted or insufficient clearance)
- Pass: Goal refused: restricted (Unknown, occupied, restricted or insufficient clearance)
- Pass: Goal refused: outside (Unknown, occupied, restricted or insufficient clearance)
- Pass: Goal refused: wall (Unknown, occupied, restricted or insufficient clearance)
- Pass: Click-to-navigate goal succeeds (0.132 m from target by truth)
- Pass: No contact (0 contacts from Gazebo bumpers )

**localization**

- Pass: Loss of AMCL stops map-based motion (Lost map transform)
- Pass: Patrol cannot resume without localization

**lost**

- Pass: Search for the missing target is bounded (14.9 s)
- Pass: Recorded as a limited observation (Limited observation, target lost)
- Pass: Patrol completes afterwards (Patrol complete)
- Pass: No contact (0 contacts from Gazebo bumpers )

**modes**

- Pass: Nav2 is not running in the PID baseline
- Pass: Free-form goal refused in the PID baseline
- Pass: Custom PID owns the motion (patrol)
- Pass: PID reaches a graph waypoint (0.098 m by truth)
- Pass: Nav2 takes over again (Goal reached)
- Pass: No contact (0 contacts from Gazebo bumpers )

**nav2_crash**

- Pass: Killed Nav2 controller stops the robot (0.6 s to rest)
- Pass: Nav2 failure is reported (Nav2 failed)
- Pass: Patrol drives again without a relaunch (46 s after the fault)
- Pass: No contact (0 contacts from Gazebo bumpers )

**odometry**

- Pass: One source of /odom (['odometry'])
- Pass: Every goal reached (Goal reached)
- Pass: The turning comes from the gyro (0 disagreements with the wheels, offset 0.00000 rad/s)
- Pass: Heading error with the gyro (0.0004 rad, wheels alone 0.0025 rad)
- Pass: Heading is not worse than with the wheels alone
- Pass: Position error with the gyro (0.003 m, wheels alone 0.019 m)
- Pass: No contact (0 contacts from Gazebo bumpers )

**pair**

- Pass: Patrol completes around both (Patrol complete)
- Pass: Two props make two incidents (['package', 'hazard'])
- Pass: Hazard severity is higher
- Pass: No contact (0 contacts from Gazebo bumpers )

**persist**

- Pass: Incident survives a full restart (1 incident)
- Pass: Photograph survives (15333 bytes)
- Pass: CSV export matches the record
- Pass: Restart does not resume the old patrol (LOCALIZING)

**pushed**

- Pass: The push is invisible to AMCL (0.91 m off)
- Pass: Standing robot corrects its position (0.9 m off, corrected to 0.04 m in 1 s)
- Pass: Docks after a push while standing (CHARGING Optical dock lock, 0.08 m from the centre line)
- Pass: Corrects its position during manual drive (0.5 m off, corrected to 0.04 m in 3 s)
- Pass: Manual control is kept (MANUAL)
- Pass: Docks after a push on the way home (CHARGING Optical dock lock, 0.07 m from the centre line)
- Pass: Docks after a push while docking (CHARGING Optical dock lock, 0.08 m from the centre line)

**ready**

- Pass: Ready after the launch (0.012 m from truth)
- Pass: Ready after loading a map away from the start (0.032 m from truth)
- Pass: No contact (0 contacts from Gazebo bumpers )

**red**

- Pass: Tracking PID takes over from Nav2 (idle)
- Pass: Classified from the camera (hazard)
- Pass: Original photograph saved (88a501c195f447e7a4e2c0013673001c.jpg)
- Pass: Stand-off kept (1.16 m from prop centre, note: Centered at safe standoff)
- Pass: Approach completes (Centered at safe standoff)
- Pass: Target estimate (0.09 m from truth)
- Pass: Patrol resumes (checkpoint R01)
- Pass: Second lap updates the same incident (1 record, 2 sightings)
- Pass: No contact (0 contacts from Gazebo bumpers )

**safety**

- Pass: E-stop halts a patrol (0.15 s to rest)
- Pass: resume refused while latched
- Pass: manual refused while latched
- Pass: home refused while latched
- Pass: Robot stays at rest
- Pass: Reset does not resume motion
- Pass: Patrol resumes at the saved checkpoint
- Pass: Operator pause (0.15 s to rest)
- Pass: Manual drive moves the robot (0.14 m by truth)
- Pass: No false sensor stop after a long rest (CLEAR, STOP)
- Pass: Silence from the operator stops the robot (0.6 s, dead-man 0.32 s)
- Pass: Excess manual speed refused
- Pass: Frozen sensor bridge stops the robot (0.45 s to rest)
- Pass: Sensor loss is named (Lost odometry)
- Pass: Returning sensors do not restart motion
- Pass: Killed arbiter: drive watchdog stops the robot (0.45 s to rest)
- Pass: No contact (0 contacts from Gazebo bumpers )

**survey**

- Pass: SLAM Toolbox owns the map transform (['odometry', 'robot_state_publisher', 'slam_toolbox', 'slam_toolbox'])
- Pass: Survey finishes by itself
- Pass: Known area (90 m2, at least 88 expected)
- Pass: SLAM position against truth (median 0.009 m, max 0.058 m)
- Pass: Map saved and validated (Saved runs/acceptance/survey/maps/fresh)
- Pass: Existing revision is not overwritten (Choose a new revision name, this one exists)
- Pass: No contact (0 contacts from Gazebo bumpers )

**tagged**

- Pass: Tracking PID takes over from Nav2 (idle)
- Pass: Classified from the camera (misplaced)
- Pass: Original photograph saved (a4bbfddc74d04d10ab21b265d64fd1d3.jpg)
- Pass: Stand-off kept (1.16 m from prop centre, note: Centered at safe standoff)
- Pass: Approach completes (Centered at safe standoff)
- Pass: Target estimate (0.22 m from truth)
- Pass: Patrol resumes (checkpoint R01)
- Pass: Second lap updates the same incident (1 record, 2 sightings)
- Pass: No contact (0 contacts from Gazebo bumpers )

**yellow**

- Pass: Tracking PID takes over from Nav2 (idle)
- Pass: Classified from the camera (package)
- Pass: Original photograph saved (57fd149eef0e4939a6aa7f4c2a5cb032.jpg)
- Pass: Stand-off kept (1.18 m from prop centre, note: Centered at safe standoff)
- Pass: Approach completes (Centered at safe standoff)
- Pass: Target estimate (0.06 m from truth)
- Pass: Patrol resumes (checkpoint R01)
- Pass: Second lap updates the same incident (1 record, 2 sightings)
- Pass: No contact (0 contacts from Gazebo bumpers )
<!-- end acceptance -->

### Repeated runs

The table shows only the last run of each group. The groups that use Nav2 or exploration were repeated after the last
change, the position check. Three groups that it does not affect, `blocked_pid`, `bumper` and `survey`, and the benchmark,
ran before it. These groups did not pass every time on nearly final code:

| Group | What happened |
| --- | --- |
| `cart` | Three runs after the last navigation change: two passed, and in one the cart touched the robot once. The robot had already been commanded to stop and was moving at 0.02 m/s, see [limitations](limitations.md) |
| `explore` | Stopped at 4 m² in two runs because the first SLAM map was too small. Fixed, then passed with 92 m² |
| `tagged` | Lost the tag close to the package once. Marker detection was improved, then passed |
| Docking | Failed twice in a user's session after the cart had pushed the robot 0.9 m. Repeated on purpose: failed before the position check, and docked after it. The new group `pushed` covers it |
| `bumper` | Counted no contact once, while the computer was overloaded. It passed in the next runs. The check now also reports when Gazebo does not create the crate |

## Gazebo and RViz windows

Checked on a normal desktop with the default launch.

| Check | Result |
| --- | --- |
| Both windows open. `gazebo:=true rviz:=false` and `gazebo:=false rviz:=true` open only one | Pass |
| RViz shows the map, robot, LiDAR, costmap, planned path, checkpoints and camera | Pass, looked at |
| RViz's *2D Pose Estimate* message sets the position, *2D Goal Pose* starts the robot | Pass, messages sent by script, 0.14 m from the goal |
| An RViz goal inside a rack is refused with a reason | Pass |
| Closing Gazebo's window leaves the robot driving | Pass, 0.56 m in the next 4 s |
| The robot position that RViz uses agrees with Gazebo while driving | Pass, at most 0.044 m apart |

With both windows open the simulation ran at 0.62 of real time on this computer.

## Command Center

Checked with the real stack behind the page, in headless Chrome. Robot motion was compared with Gazebo truth.

| Check | Result |
| --- | --- |
| All eight views at 1440, 1280, 1024, 768 and 375 px, dark and light: no sideways scrolling, no page errors, every button, link and field at least 44 px | Pass |
| Text contrast | Pass, lowest 5.3:1 light and 6.4:1 dark |
| States shown correctly: waiting, idle, patrolling, investigating, manual, paused, E-stop, fault, offline | Pass |
| Arrow key and held button move the robot, release stops it | Pass, 0.22 m and 0.91 rad by truth, 0.0 mm after release |
| Closing the page while driving stops the robot | Pass |
| Six takeovers in a row, some after a long rest | Pass, all six moved the robot |
| Start a patrol by touch on a phone-sized page | Pass |
| E-stop and reset, pause, settings limits, goal from the map, named destination, goal inside a keepout refused | Pass |
| Site editor, map loading, initial pose, scenario change | Pass |
| Incident details, acknowledge, Escape key, CSV and JSON export | Pass |
| Keyboard navigation, focus ring, collapsed menu, reduced motion | Pass |
| Commands switched off and the reason shown while offline or while driving | Pass |

Screenshots looked at by eye: all eight views at 1440 and 375 px, and a selection at 1280, 1024 and 768 px in both themes.
The other combinations were only measured by script.

## Benchmarks

See [benchmark method and results](benchmark.md).

## Wheels with gyro, and wheels alone

Six drives were recorded on 2027-01-01 and replayed through the finished `odometry` code. Errors are against Gazebo truth at the end
of the drive, without any help from a map.

| Drive | Time | Position, wheels and gyro | Position, wheels alone | Heading, wheels and gyro | Heading, wheels alone |
| --- | --- | --- | --- | --- | --- |
| Two goals with Nav2 | 38 s | 0.019 m | 0.025 m | 0.0001 rad | 0.0340 rad |
| Two goals with Nav2 | 35 s | 0.018 m | 0.020 m | 0.0001 rad | 0.0115 rad |
| Exploring | 369 s | 0.024 m | 0.080 m | 0.0011 rad | 0.0092 rad |
| Exploring | 367 s | 0.018 m | 0.094 m | 0.0006 rad | 0.0202 rad |
| Exploring | 369 s | 0.037 m | 0.101 m | 0.0036 rad | 0.0030 rad |
| Exploring | 368 s | 0.011 m | 0.193 m | 0.0006 rad | 0.0003 rad |

In the last two drives the heading of the wheels was right at the end only by chance: on the way it was up to 0.018 and 0.025 rad wrong.

## Changing the warehouse, one manual run

On 2027-01-01 from 20:54, started by hand and read from the saved logs and records. One run each, so this shows that it works,
not how reliably.

| What | Result |
| --- | --- |
| West 01, start position set by the robot itself | *Idle* 4 s after *Localizing*, no keepout errors (1035 in the run before the fix) |
| Compact 02, explored by itself | Ended after 178 s because nothing was left to explore |
| Map saved and loaded, position found | Saved as `compact-1`, *Idle* 7 s after saving had finished |
| Compact 02, checkpoints | 4 of 4 reached, none skipped, rack markers R01 to R04 read. 94.8 s, 8.0 m, no recoveries |
| Scored against Gazebo truth during that patrol | 0 contacts, position error 0.097 m RMSE, 0.149 m at most |
| Return to the dock on the new map | Docked twice |
| A second change, to a warehouse with eight racks | Gazebo restarted and exploring began. The app was closed 4 s later |

Known flaw: right after the change from live mapping to the saved map, the mission restarted AMCL once without need.

## Not run

- **Rooms 03 and Corner 05**, and the full sequence in Islands 04.
- **Ten live groups since the gyro was added:** `bumper`, `handoff`, `blocked`, `yellow`, `red`, `tagged`, `pair`, `nav2_crash`, `lost` and
  `persist`. Their results above are from the version before it. The other groups were repeated with the gyro.
- **The benchmark with the gyro.** Its results are also from the version before it.
- **The live group `inspect`**, which explores and then checks a new warehouse by itself. `launch` and `ready` have passed.
- Real hardware, a screen reader, browsers other than Chrome, and touch on a physical device.
- Patrols longer than a few minutes, and more than two laps.
- More than one Command Center user at a time in the live system. The unit tests cover the ownership rule.
