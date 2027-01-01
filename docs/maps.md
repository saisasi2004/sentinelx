# Map lifecycle

1. **Start mapping.** Launch with `navigation_mode:=mapping`, or choose Mapping in the Command Center while the
   robot is at the survey origin `[0, 0, 0]`. The map frame is anchored there.
2. **Drive.** *Guided survey* follows seven checkpoints around the aisles. *Explore* drives to the nearest useful
   frontier with Nav2, for up to 360 s. *Manual* also works. Exploration ends when no reachable frontier is left.
3. **Save.** Choose a new revision name. The map image, its metadata and the SLAM pose graph are written to a
   temporary folder, validated, and then renamed in one step. An existing revision is never overwritten.
4. **Load.** Choose the revision in the Command Center, then set the initial pose. AMCL must converge before any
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

## Two SLAM choices

- **Out-of-range rays.** SLAM Toolbox ignores rays that hit nothing within 3.5 m, which left unknown stripes along
  the aisle centres and made some checkpoints unreachable. `mapping_scan` reports them just beyond the SLAM range,
  so they clear space without adding obstacles.
- **Loop closing is off.** The rack rows look the same from most places, and a wrong loop closure would damage the
  map. Scan matching alone was accurate enough here, see the [test report](test-report.md). A larger building
  would need loop closing.
