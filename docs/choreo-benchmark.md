# 8817 Choreo simulation benchmark

Use a fresh simulator at the blue-origin starting pose (2 m, 4 m, 0°). Select **SIM - Choreo Benchmark** under **Auto Choices**. Enable Autonomous and leave the controller alone for about 14 seconds. Switch to Disabled before changing routines. Restart simulation to repeat from the same position. The command refuses to start if the estimate is more than 25 cm or 10° from the first reference.

To run without a driver station from PowerShell:

```powershell
.\gradlew.bat test --tests "*ChoreoBenchmarkTest" --rerun-tasks
```

## Inspect a run

Use the AdvantageScope Field tab for these sources under `RealOutputs`:

- `Odometry/Trajectory` as a trajectory and `Odometry/TrajectorySetpoint` as a ghost
- `Odometry/Robot` as the estimated pose and `Simulation/GroundTruth` as the simulated pose

Graph `Choreo/TruthErrorMeters` and `Choreo/EstimatedErrorMeters` separately from the Field tab. Both measure distance from the time-indexed reference. A low estimated error with high truth error points to localization. If both rise together, inspect module speed saturation and drive response. Check `Choreo/Status` for completion before using the scores.

## Routes and scoring

| Path | Seconds | Motion |
|---|---:|---|
| BenchStraight | 1.2 | Accelerate and brake over 1.25 m |
| BenchSCurve | 3.2 | Reverse field X while strafing across the centerline |
| BenchRotate | 1.6 | Translate and turn 90° together |
| BenchEight | 6.0 | Trace a figure eight while returning to 0° |

Each path has 0.40 seconds of closed-loop endpoint hold. The follower uses field-relative velocity feedforward and pose feedback, then converts to robot-relative speeds. No estimator reset or teleport occurs between paths. MapleSim ground truth is used for scoring and camera simulation only.

The terminal prints RMS and peak distance during motion, plus endpoint distance and absolute heading error after settling. Endpoint PASS requires **under 5 cm and under 2°** for each leg. The automated test also checks RMS below 20 cm for both poses.

The four files under `src/main/deploy/choreo` are analytical ChoreoLib schema v3 test fixtures with no force feedforward or events. They are not editor projects or dynamics-optimized trajectories. Run `python tools/generate_choreo_bench.py` to regenerate them. Keep separate backups of any editor exports before regenerating. The benchmark is simulation-only and uses fixed blue-origin coordinates on either alliance.
