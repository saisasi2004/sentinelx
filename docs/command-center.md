# Command Center

Plain HTML, CSS and JavaScript, served by FastAPI from `127.0.0.1`. There is no build step, CDN, web font or
external request.

![Benchmark Lab](images/benchmark-lab.png)

## Views

| View | Use |
| --- | --- |
| Mission Control | Live map, camera, state and patrol progress |
| Mapping | Load another warehouse and follow its exploration and check. Survey, explore, save, load and label maps, set the pose, edit waypoints, keepouts and the route |
| Navigation | Go to a map point, a rack or a saved waypoint, see the planned path and costmaps, change the navigation mode |
| Perception | Annotated camera and current detections |
| Incidents | Search, sort, filter, evidence, history, acknowledge, resolve, CSV and JSON export |
| Benchmark Lab | Nav2 and PID comparison, incident distribution, run history |
| Manual drive | Hold to drive, with a LiDAR clearance view |
| Diagnostics | Scenarios, parameters, node health, topic rates, and how well wheels and gyro agree |

*Start patrol* or *Resume*, *Pause*, *End mission*, *Return* and *E-stop* are on every view. When a control is off, a line under the
title says what to do first.

Values come from ROS topics or the database. A missing value is shown as a dash. If telemetry stops, the page says so
and disables commands.

## Design tokens

Defined as CSS variables at the top of `web/style.css`, with a dark set and a light set.

| Token | Dark | Light | Use |
| --- | --- | --- | --- |
| `--bg`, `--panel`, `--raised` | `#0d1015`, `#161a21`, `#202630` | `#f1f4f8`, `#fff`, `#eef2f7` | Surfaces |
| `--text`, `--muted` | `#f0f3f8`, `#a0abbb` | `#192331`, `#526073` | Text |
| `--accent` | `#83baff` | `#175aa9` | Selection, links, focus ring |
| `--good`, `--warn`, `--bad` | `#65dcb0`, `#efbc72`, `#ff8887` | `#087057`, `#934c08`, `#bb2d38` | Status, always with a word |
| `--radius`, `--gap`, `--motion` | 16 px, 18 px, 160 ms | same | Shape, spacing and motion |

Text uses the system font stack with tabular numbers. Reduced-motion settings remove transitions.

## Security

The server listens on localhost only and there are **no user accounts**. It checks the host name and origin of
commands, and accepts one manual operator at a time. Closing that operator's page stops the robot. Commands are validated again in
the mission node, and speeds again in the arbiter.

Do not expose the port to a network. Anyone who can reach it, or the ROS domain, can drive the robot. For remote
use, connect through an SSH tunnel:

```bash
ssh -L 8080:127.0.0.1:8080 user@robot-computer
```
