# Changelog

All changes that users notice. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

This will become version 0.1.0, the first release.

### Added

- Simulated TurtleBot3 Waffle Pi in an original warehouse, for ROS 2 Jazzy and Gazebo Harmonic.
- Mapping with SLAM Toolbox: a guided survey, or exploring by itself. Maps are saved as revisions and checked against the warehouse.
- Patrols with Nav2, and a custom PID route follower to compare it with.
- Detection of coloured objects and ArUco markers. The robot drives closer, takes photos and records an incident.
- Docking at a marker, with a simulated battery.
- A safety node as the only source of `/cmd_vel`, with LiDAR stop, keepout zones, dead-man control and E-stop.
- The Command Center, a local web page to control everything, with incident history and benchmark results.
- Four more warehouses. Choose one on the page, and the robot explores it and then checks every checkpoint.
- Odometry from wheels and gyro together. It notices wheel slip and pushes, and then checks the position sooner.
- The robot finds its start position by itself after the launch and after loading a map.
- Unit tests, live checks scored against Gazebo truth, and a repeatable benchmark.

### Known gaps

- Changing the warehouse has been tried once. See [what has not been run](docs/test-report.md#not-run).

[Unreleased]: https://github.com/saisasi2004/sentinelx/commits/master
