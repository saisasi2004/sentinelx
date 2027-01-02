# Engineering notes

Problems that only showed up when the whole system was running, with their causes and fixes. They explain many values and checks in
the code that look strange at first. All are from 2027-01-01.

## Found in live runs

| Found | Cause | Fix |
| --- | --- | --- |
| Nav2 drove up to a blocked aisle instead of around it | Nav2's per-source `max_obstacle_height` defaults to 0, so both costmaps discarded every LiDAR return | Set to 2.0 m |
| Robot turned back and forth at a goal | Pose noise at the edge of the tolerance, and a new path every second | Replan only when the path is invalid. The stateful controller used at first caused another stall and was switched off later, see below |
| Docking failed at 1.2 m | ArUco's default threshold broke the marker border up under sensor noise: 1 of 68 captured frames detected | Threshold constant 15: 58 of 68, the others were cut off by the image edge |
| Nav2 or AMCL sometimes never started | FastDDS dropped a lifecycle response and the manager waited forever | The mission restarts the affected group, at most three times |
| Checkpoint R02 unreachable on the first map | SLAM ignores rays without a return, which left unknown stripes in the aisles | `mapping_scan` reports them as free space |
| Robot stopped in passable cross aisles | The arbiter used eight coarse distance sectors | It now sweeps the real body outline through the LiDAR points |
| Same prop recorded twice from opposite sides | Coloured props had no position | Range from LiDAR at the same bearing, and matching by map position |
| Second prop in view was forgotten | Only the first target was kept | Confirmed targets are queued, hazards first |
| Approach ended early | One missed frame counted as a lost target, and the time limit ignored distance | Short dropouts tolerated, limit grows with distance |
| Adding a test scenario invalidated the map | The whole facility file was compared | Only geometry is compared |
| Frequent camera gaps | 500 Hz clock messages woke every Python node | 100 Hz clock and an event-driven executor |
| Map save failed from the mission | The save reused an executor that was already running | Separate executor |
| PID baseline drove back into a blockage | It marked a graph edge, but the robot was already next to the following node | It remembers the obstacle position and avoids every route that leads to it |
| Slow approaches ran into their time limit | The robot stopped to turn for every small aiming error | It drives while turning, slower the further off it points |
| Exploration gave up at once | The first SLAM map is nearly empty | It waits for a usable map |
| PID detour stopped between two racks | Wheel odometry had drifted 0.1 m and the gap is 0.66 m wide | LiDAR gap centring in the baseline |
| Package tag lost at 1.1 m | The detector tried a second image scale only when the first found no tag at all, and a rack tag was visible behind | Both scales always run and are merged |
| PID baseline froze beside a rack corner | The stop also blocked the turn that would free it, and brief clearance pauses kept resetting the retry timer | It turns on the spot towards the free side, at most six times per leg, and the timer keeps running |
| Saved waypoints could not be chosen as Nav2 destinations | The list only held the baseline's graph nodes | It lists racks and saved waypoints under Nav2 |
| PID baseline heading 0.2 rad off after two turns | The wheels slipped when turns started too fast, and wheel odometry counted the slip as rotation | Turn acceleration limited to 1 rad/s² and turn rate to 0.65 rad/s: 0.003 and 0.037 rad in two runs |
| Exploration stuck beside the restricted zone | The whole keepout margin was solid in the costmaps, so paths ran along its edge while the body check refused to move | Only the zone is solid, its margin is very costly and then fades out |
| Nav2 odometry 0.6 to 0.8 m off after a patrol, against 0.06 m for the PID baseline | Turns started and ended abruptly, so the robot slid. Nav2 often reported arrival while still turning at 0.5 rad/s | The arbiter ramps every commanded turn, and Nav2 keeps control until the robot rests: 0.10 and 0.17 m in two patrols. Safety stops stay immediate |
| Nav2 waited 18 s near a goal, once until it gave up | Its controller latched "position reached", so after a small AMCL correction it turned but no longer drove | Latch switched off |
| A patrol ended in a fault although Nav2 had arrived | The pose was corrected just after arrival and missed the mission's own tolerance | The same goal is requested again, at most twice, before a fault |
| Driving by hand from the page sometimes did nothing | Three causes. The first movement after a 5 s rest looked like an AMCL loss. Manual mode never recovered from that short stop. The page dropped its control flag when an older status arrived late | AMCL silence now counts from the start of movement, manual mode gets its controller back, and the page waits for newer status. Six of six takeovers moved the robot, measured against Gazebo |
| Robot deadlocked at the corner of a narrow cross aisle | A stop for a close obstacle also blocked the turn away from it | If the turn on the spot is clear, only the turn is allowed: two detours without a recovery, before 2 and 4 recoveries and one fault |
| Status label was green in the fault state | Its colour followed the safety state only | Red for a fault, amber while paused |
| Diagnostics showed `clear` while another scenario was loaded | The page did not know the loaded scenario | It is published and shown |
| Nav2 gave up after the moving cart had blocked its path for a moment | It resent the old path, but its controller only looked for the robot on the first 1.5 m | It searches the whole path |
| Exploration sometimes ended at once with 4 m² | SLAM adds scans only while the robot moves, and the first scan alone showed no reachable target | The robot first turns on the spot to look around |
| An RViz goal went straight to Nav2, past the mission's checks | Nav2 listens to `/goal_pose` itself | The mission receives it and applies the same checks as for a goal from the page |
| The first look-around of exploration added nothing to the map | SLAM Toolbox adds a scan only after about 0.16 m of travel, not after a turn | The robot creeps towards open space instead |
| Package tag lost at the end of an approach | Camera noise hid it for up to 7 frames at about 1 m, and the search turned away from the side where it was last seen | A 3×3 blur before detection (91 to 100 % of 586 recorded frames), and the search starts on the side of the last sighting |
| Docking failed with "Dock range or pose invalid" | The moving cart had pushed the standing robot 0.9 m sideways. The wheels did not turn, so AMCL kept the old position and the app called it healthy | The mission compares LiDAR and map twice a second, finds the matching place within 1.6 m and corrects the position |
| Robot pushed between two racks could not leave | It had no room to turn, and turning was the only thing it tried | It drives straight out first, then turns |

## Found while adding the gyro

The gyro samples were recorded in six drives and compared with Gazebo truth. Added up alone, they were 0.0001 to 0.004 rad wrong, so
every larger error came from the program around them.

| Found | Cause | Fix |
| --- | --- | --- |
| Heading up to 0.017 rad wrong, hardly better than the wheels | The last slow creep of a goal counted as rest, so a real turn was learned as a gyro offset | Rest is measured from where it began, and only what the gyro reports beyond the wheels counts as offset |
| Heading 0.020 rad wrong after six minutes of exploring | After a short rest the learned offset was mostly noise, and noise adds up | The offset is used only when it is clearly larger than its uncertainty |
| SLAM was 0.25 m wrong for a moment, although the odometry was right | Its settings came from the time of poor odometry, so it preferred any scan match | SLAM trusts the odometry more, see [maps](maps.md#three-slam-choices) |

## Other warehouses

Four more warehouses, a list on the Mapping page to load one, and an automatic sequence: explore, save, load,
find the position, check the checkpoints. Loading one restarts the simulation, because every node reads its warehouse at the start
and odometry cannot be set back to zero. Tried once by hand with Compact 02: explored, saved, and 4 of 4 checkpoints checked.

## Found in the first manual tries

| Found | Cause | Fix |
| --- | --- | --- |
| The terminal repeated *KeepoutFilter: Failed to get costmap frame* five times a second, 1035 times in one run | AMCL waited for a start position, so the `map` frame did not exist. The page asked the operator for it, although the app knows where it placed the robot | The mission gives AMCL the launch pose, or the last trusted position after a map change. In the next four starts of Nav2 there were no such errors |
| The box *Environment* was missing | The browser kept the old page, because the server sent no cache rule | Every answer now asks the browser to check for a newer version, and the page reloads when the server was started again. Loading another warehouse from the page then worked |
