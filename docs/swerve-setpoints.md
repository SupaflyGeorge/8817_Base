# Swerve setpoint A/B benchmark

The control is the original `SIM - Choreo Benchmark`. The candidate is `SIM - Choreo Constrained`. Both use the [same four paths and follower](choreo-benchmark.md), in the same order, with the same 400 ms endpoint holds and two simulated cameras. No pose resets occur between legs. Start each option in a fresh simulation, then enable Autonomous. Comparison is simulation-only. The commands do not change the real robot, manual driving, characterization or the camera benchmark.

## Run both from Windows PowerShell

```powershell
.\gradlew.bat test --tests "*ChoreoBenchmarkTest" --tests "*ConstrainedChoreoTest" --tests "*SwerveLimiterTest" --rerun-tasks --console=plain
```

Use the CONTROL and LIMITED rows in test output. Gradle starts a separate JVM per test class to isolate the arena, HAL and AutoBuilder. The harness enables autonomous before driving so disabled mode cannot reset steering PID history. Noise varies across camera and gyro runs. Repeat before drawing conclusions from small differences.

## What changes

Both groups receive the same Choreo field-relative velocity feedforward and position feedback. The control uses WPILib discretization, module optimization and cosine scaling. The candidate starts each command from measured states and carries the previous dispatched state between legs. PathPlanner performs its own discretization, so its inputs are continuous robot-relative speeds. It models motor torque, battery voltage, robot mass, inertia, traction, wheel radius and gearing. PathPlanner's per-module force feedforward is intentionally unused.

The steering rate is 75% of the X44 FOC free speed divided by 26.09, about 22.18 rad/s. This provisional loading margin needs physical verification. The simulated drive current limit is 80 A per motor. The friction coefficient of 1.2 is an estimate. A final per-module guard limits wrapped angle steps, projects requested speed onto the scheduled direction and compensates measured steering lag. It bounds signed speed changes by μg times 20 ms (0.23536 m/s). The generator starts from those final commands on the next step. Stopping or cancelling bypasses the limiter so a stale target cannot keep driving.

## Interpret results

Under `RealOutputs/Choreo`, check `Constrained` and `Status`. Each leg reports RMS and peak tracking errors against ground truth during motion, and endpoint error after settling. PeakSteerRequestRadPerSec and PeakWheelStepMps describe command changes including the hold, not measured shaft speed or slip. The test requires all four legs to finish below 5 cm and 2 degrees, with both RMS values below 20 cm. It separately checks that the candidate obeys both command bounds. The actual robot can still slip or lag.

The TOTAL line pools motion samples from all four legs for tracking RMS. Steering request RMS and wheel-step RMS pool all modules and all cycles including the holds. Wrapped angles avoid false jumps across ±180°. These are reference changes, not sensor velocities. In particular, the control can request a large turn while a wheel is nearly stopped.
