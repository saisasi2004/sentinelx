# Limitations and troubleshooting

## Limitations

- **Simulation only.** No hardware test, no safety certification. Battery charge and charging are simulated.
- **The gyro measures turning only.** A push straight to the side, without a turn, is invisible to wheels and gyro. Only the LiDAR check
  finds it. The simulated gyro has noise but no offset, so a real one will do worse. With an offset of 0.005 rad/s added to the
  recordings, the heading was up to 0.023 rad wrong after six minutes.
- **Changing the warehouse has been tried only once.** Compact 02 worked from exploring to the last checkpoint. Rooms 03, Islands 04 and
  Corner 05 have not been checked to the end, see the [test report](test-report.md#not-run).
- **Changing the warehouse restarts everything.** A live map that is not saved is lost, and the robot starts at its dock again. The
  battery starts full.
- **Every warehouse is flat and small.** Up to eight racks, because there are eight rack markers, and walls only along the axes.
- **SLAM loop closing is off** because the rack rows look alike. This suits a building of this size.
- **LiDAR sees one height.** Objects above or below about 12 to 18 cm are invisible to the safety arbiter and costmaps.
- **Colour detection is simple.** It finds saturated red and yellow shapes under this lighting. It does not recognise
  objects, and its quality score is not a probability.
- **Moving objects can hit a stopped robot.** The robot stops for a moving cart but does not back out of its way.
  The test cart follows a fixed path and does not stop, so it sometimes touches the waiting robot and can push it.
- **A robot that is moved far away can stay lost.** In Nav2 mode it compares LiDAR and map, and corrects a push of up to
  about 1.5 m. The two halves of the warehouse look alike to the LiDAR, so after a longer move it does not guess. In two of
  four such tests it noticed and asked for its position, in the other two it did not. Set the position in Mapping after
  moving the robot in Gazebo. With objects close around the robot, a push can also stay unnoticed.
- **Blockages are not identified.** The record says that LiDAR saw an obstacle, not what it was.
- **The PID baseline drifts.** It uses wheels and gyro alone, without the map, so its position error grows with distance. It must
  start at the origin.
- **AMCL needs a starting pose.** The mission gives it the launch pose, or the last trusted position after a map change. If neither is
  certain, for example after a loss of position, set it in Mapping. It does not relocalize globally by itself.
- **One robot and one operator.** The Command Center has no user accounts and must stay on localhost.
- `sentinelx/survey.py` is a stand-alone survey tool. The launch files do not use it.

## Troubleshooting

| Symptom | Cause and action |
| --- | --- |
| *Nav2 is still activating* for more than 20 s | Nav2 missed a startup message. The mission restarts it by itself. If it reports a fault after three attempts, launch again |
| *Lost LiDAR or arbiter inputs*, *Lost camera* | The computer is overloaded and the simulator stalled. Close other programs, then resume |
| *Map registration mismatch* | `facility.yaml` geometry changed after the map was made. Make a new map |
| *Goal not clear* | The point is unknown, occupied, in a keepout, or within 0.36 m of a boundary |
| Port 8080 in use | Launch with `port:=8090` |
| Two stacks interfere | Give each its own `ROS_DOMAIN_ID` and `GZ_PARTITION` |
| `libfastcdr` version error while building | Old CMake cache after a ROS update: `scripts/build --cmake-clean-cache` |
| No LiDAR or camera at all after launch, robot stays in *Localizing* | Gazebo's renderer sometimes hangs while starting. Stop the launch and start it again |
| No Gazebo or RViz window | The terminal has no display, for example over SSH. The simulation still runs, and the Command Center works |
| Simulation slower than real time | The two windows use the GPU too. Launch with `gazebo:=false rviz:=false` |
| Camera topic missing | Gazebo cannot render. Check the GPU driver and `/dev/dri` |
