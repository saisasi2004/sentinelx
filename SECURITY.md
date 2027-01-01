# Security

## Report a problem

Please **do not open a public issue**. Use GitHub's
[private report form](https://github.com/saisasi2004/sentinelx/security/advisories/new). Describe what an attacker could do, how to
repeat it, and the commit you used.

This is a volunteer project, so there is no fixed response time. You will be told when the problem is confirmed and when it is fixed,
and you will be named in the release notes if you want that.

## Supported versions

Only the newest state of the `master` branch gets fixes.

## What SentinelX protects, and what it does not

SentinelX is a **simulation for one person on one computer**. The Command Center listens on `127.0.0.1` only and has **no user
accounts**. It refuses commands from other web pages, and it checks every command again in the robot's own nodes.
[Command Center](docs/command-center.md#security) has the details.

These are security problems, please report them:

- Another web page, or another host, can send commands or read data.
- A request can read or write files outside the SentinelX data folder.
- A request can crash the safety node, or make the robot move past its limits.

These are known limits, not security problems:

- Everybody who uses the same computer can open the Command Center.
- Everybody who can reach the ROS 2 domain or the Gazebo partition can control the robot. ROS 2 is used without SROS 2 encryption.
- It is not safe on real hardware. Its safety logic has only been tested in simulation and is not certified.
