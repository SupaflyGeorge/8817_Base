# 8817 camera comparison

Start a fresh simulator at (2 m, 4 m, 0 degrees) so the same open-loop motion starts in the same place. Connect AdvantageScope, choose **SIM - Camera Benchmark** under **Auto Choices** in the dashboard, and enable Autonomous. Leave the controller alone. Switching to Teleop or Disabled interrupts the run. Only use results when `RealOutputs/Benchmark/Status` reads `Complete`. Restart simulation for independent runs.

The terminal prints a row for each camera count. AdvantageScope keeps the metrics under `RealOutputs/Benchmark/2Cam`, `3Cam` and `4Cam`. Mount order is front left, rear right, front right, rear left. Counts use the first N cameras. All three estimators share simulated 250 Hz wheel and gyro readings as well as the frames from their common cameras. The extra simulated cameras supply the benchmark only. The normal estimator, real hardware and replay do not use benchmark corrections.

## Protocol

- 0–1 s — Warm up at rest. Initialize each estimate from the current simulated pose.
- 1–10 s — Forward/reverse, strafe, combined translation and rotation, then spin. Score 450 samples per configuration.
- 10–11 s — Stop and settle.
- 11–14 s — Displace only the three benchmark estimates by +0.75 m in field X. Discard frames captured before this reset. Measure recovery while stopped. This is a controlled translation error, not a collision or heading disturbance.

## Interpreting the numbers

RMS, nearest-rank P95 and peak use Euclidean translation error during motion. Heading RMS uses wrapped angular error in degrees. Coverage is the percentage of motion samples with a fused frame captured in the last 150 ms. Frame totals count measurements admitted per camera across the whole run. Recovery is confirmed at the tenth consecutive sample within 5 cm. A value of -1 means no confirmed recovery before timeout. Times use simulated 20 ms cycles.

The provisional pass limits are RMS ≤10 cm, P95 ≤20 cm, heading RMS ≤3° and confirmed recovery within 1 second. These are team targets. The automated software tests check functionality independently of that score. Camera noise varies, so compare multiple runs before buying hardware. The simulation cannot measure Orange Pi throughput, real occlusion or mounting error.

## Calibration limits

MapleSim flags the inherited 0.004 kg m² steering inertia as below its suggested range. It is an estimate and should be verified on the finished module. The benchmark keeps the same model for all three configurations. Never treat the reported accuracy or recovery times as guarantees for physical cameras.

For a headless comparison on Windows run `./gradlew.bat test --tests "*LocalizationBenchmarkTest" --rerun-tasks` in PowerShell. See the test standard output or the Gradle test report for all three rows.
