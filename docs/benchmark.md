# Benchmark: Nav2 and the PID baseline

## Method

`scripts/benchmark` patrols all eight racks with each stack and starts a fresh simulator for every run.

| Kept equal | Value |
| --- | --- |
| Start, route, dwell | Origin, R01 to R08, the same dwell at each checkpoint |
| Speed limit and arbiter | 0.20 m/s, identical safety settings |
| Scenario and seed | Each pair uses the same prop position and simulator seed, and runs close together in time |
| Limit | 300 simulated seconds |

| Differs | Nav2 | PID baseline |
| --- | --- | --- |
| Localization | AMCL on the saved map, with wheels and gyro | Wheels and gyro only |
| Planning | A* on live costmaps | Shortest path on a fixed graph of aisles |
| Control | Regulated pure pursuit | Custom PID |

**This compares two complete stacks, not two controllers.** Differences in position error come mostly from localization.

Time and travel come from the mission, in simulated time. Position error and contacts come from simulator truth.
*Checkpoint error* is what the robot believes, and *truth RMSE* is how wrong that belief was over the run.
A failed run counts in the success rate, and its other values stay in the averages.

To repeat it and show the runs in the Command Center:

```bash
source install/setup.bash && scripts/benchmark --into ~/.local/share/sentinelx
```

## Reading the results

- Both stacks finished every run without touching anything. Three runs per case are too few for small differences.
- The PID baseline needed 16 to 21 % less time and its position was more exact. The route is short, the floor is flat and the
  baseline starts at a known point, so wheel odometry has little time to drift. Its error grows with distance, and AMCL's
  does not.
- Only Nav2 can go to any free point, follow operator waypoints or start away from the origin.
- Why Nav2 takes longer per checkpoint was not analysed.

## Results

**These runs are from before the gyro was added.** Both stacks then used the wheels alone for their odometry.

<!-- benchmark -->
Run 2027-01-01 16:23, 2 stacks at a time on 12 CPU threads. Mean ± standard deviation, n runs measured.

### Scenario `clear`

| | Nav2 | PID baseline |
| --- | --- | --- |
| Successful runs | 3 of 3 | 3 of 3 |
| Mission time, s | 155.74 ± 7.26 (n 3) | 123.66 ± 0.15 (n 3) |
| Travel, m | 13.08 ± 0.02 (n 3) | 12.75 ± 0.01 (n 3) |
| Checkpoint error, m | 0.11 ± 0.01 (n 3) | 0.09 ± 0.00 (n 3) |
| Truth RMSE, m | 0.05 ± 0.00 (n 3) | 0.01 ± 0.01 (n 3) |
| Incident response, s | not measured | not measured |
| Recoveries | 0.00 ± 0.00 (n 3) | 0.00 ± 0.00 (n 3) |
| Contacts | 0.00 ± 0.00 (n 3) | 0.00 ± 0.00 (n 3) |

### Scenario `yellow`

| | Nav2 | PID baseline |
| --- | --- | --- |
| Successful runs | 3 of 3 | 3 of 3 |
| Mission time, s | 198.86 ± 2.24 (n 3) | 166.30 ± 1.19 (n 3) |
| Travel, m | 16.02 ± 0.43 (n 3) | 16.27 ± 0.04 (n 3) |
| Checkpoint error, m | 0.11 ± 0.00 (n 3) | 0.09 ± 0.00 (n 3) |
| Truth RMSE, m | 0.05 ± 0.00 (n 3) | 0.02 ± 0.01 (n 3) |
| Incident response, s | 24.82 ± 0.03 (n 3) | 24.67 ± 0.27 (n 3) |
| Recoveries | 0.00 ± 0.00 (n 3) | 0.00 ± 0.00 (n 3) |
| Contacts | 0.00 ± 0.00 (n 3) | 0.00 ± 0.00 (n 3) |

### Every run

| Mode | Scenario | Seed | Result | Time, s | Travel, m | Checkpoint error, m | Truth RMSE, m | Contacts | Real-time factor |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nav2 | clear | 1 | success | 154 | 13.1 | 0.11 | 0.05 | 0 | 0.77 |
| nav2 | clear | 2 | success | 150 | 13.1 | 0.12 | 0.05 | 0 | 0.78 |
| nav2 | clear | 3 | success | 164 | 13.1 | 0.11 | 0.05 | 0 | 0.78 |
| pid_baseline | clear | 1 | success | 124 | 12.7 | 0.09 | 0.01 | 0 | 0.79 |
| pid_baseline | clear | 2 | success | 123 | 12.7 | 0.09 | 0.01 | 0 | 0.79 |
| pid_baseline | clear | 3 | success | 124 | 12.8 | 0.09 | 0.02 | 0 | 0.82 |
| nav2 | yellow | 1 | success | 199 | 15.9 | 0.11 | 0.05 | 0 | 0.75 |
| nav2 | yellow | 2 | success | 197 | 15.6 | 0.11 | 0.05 | 0 | 0.73 |
| nav2 | yellow | 3 | success | 201 | 16.5 | 0.11 | 0.05 | 0 | 0.74 |
| pid_baseline | yellow | 1 | success | 165 | 16.3 | 0.09 | 0.03 | 0 | 0.77 |
| pid_baseline | yellow | 2 | success | 167 | 16.3 | 0.09 | 0.02 | 0 | 0.74 |
| pid_baseline | yellow | 3 | success | 166 | 16.2 | 0.09 | 0.02 | 0 | 0.75 |
<!-- end benchmark -->
