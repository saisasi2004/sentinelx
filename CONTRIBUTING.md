# Contributing to SentinelX

Thank you for helping. Bug reports, ideas, documentation, new warehouses and code are all welcome.

Please follow the [code of conduct](CODE_OF_CONDUCT.md). Report security problems [privately](SECURITY.md), not in an issue.

## Ways to help

- **Report a bug** or **suggest an idea** with the [issue forms](https://github.com/saisasi2004/sentinelx/issues/new/choose).
- **Try what has not been tried.** The list is in the [test report](docs/test-report.md#not-run).
- **Work on a known limit** from the [limitations page](docs/limitations.md).
- **Add a warehouse.** It is one YAML file, see [maps](docs/maps.md).

For a larger change, open an issue first, so that nobody works on something that does not fit.

## Set up

Follow [Install](README.md#install) in the README. The unit tests need one more package:

```bash
scripts/dependencies -r requirements-test.txt
```

The build links to the source files. After editing Python, web or configuration files, restart SentinelX. After adding a
file, or changing a message or `CMakeLists.txt`, run `scripts/build` again.

## Where things are

| Folder | Content |
| --- | --- |
| `src/sentinelx_bringup/sentinelx/` | All nodes and their logic |
| `src/sentinelx_bringup/bin/` | Small start files, one for each node |
| `src/sentinelx_bringup/config/` | Warehouses, Nav2, SLAM, bridge and settings |
| `src/sentinelx_bringup/web/` | The Command Center: plain HTML, CSS and JavaScript |
| `src/sentinelx_interfaces/` | Messages, service and action |
| `tests/` | Unit tests. They start no simulator |
| `scripts/` | Build, test, live checks, benchmark and reports |

The [architecture page](docs/architecture.md) explains how the parts work together.

## Rules that must stay true

1. **Only the safety node publishes `/cmd_vel`.** Every other part asks for a speed, and the safety node decides.
2. **Simulator truth is only for scoring.** The robot must never use its true Gazebo position to drive or decide.
3. **Results are measured, never typed in.** `scripts/report` writes the tables. If something was not tested, say so.
4. **The Command Center stays local.** It listens on `127.0.0.1` and loads nothing from the internet: no CDN, fonts or trackers.
5. **Every button works.** No placeholders and no invented values. A missing value is shown as a dash.

## Before you open a pull request

Run the checks. The first two also run on GitHub for every pull request:

```bash
scripts/lint
```

```bash
scripts/test
```

If you changed how the robot behaves, also run the live checks that fit, for example:

```bash
source install/setup.bash && scripts/acceptance launch safety
```

[Acceptance](docs/acceptance.md) lists all groups. They need a GPU, so they do not run on GitHub. Write in the pull request which
ones you ran and what came out.

Then:

- Keep one topic per pull request, and explain why the change is needed.
- Add or change a unit test when behaviour changes.
- Update the documentation, and add a line to [CHANGELOG.md](CHANGELOG.md) if users will notice the change.
- Match the style of the file you are editing. Do not reformat code that you do not change.
- Start new source files with `SPDX-License-Identifier: Apache-2.0` in a comment.

## Files made by others

Add models, images, icons or code only if their licence allows use, change and sharing in an Apache-2.0 project, also for
commercial use. Licences with *NonCommercial* or *NoDerivatives* do not fit. List every such file in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) with its origin, licence and changes.

## Licence of your contribution

You keep the copyright of your work. By contributing you agree that it is published under the [Apache License 2.0](LICENSE), as
section 5 of the licence says. There is nothing to sign.

## Who decides

The maintainer, [@saisasi2004](https://github.com/saisasi2004), reviews and merges pull requests. This is a volunteer project, so an
answer can take some time.
