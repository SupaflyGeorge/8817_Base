# Acceleration feedforward study

The **SIM - Choreo Limited + FF** selector runs the constrained controller with a signed acceleration voltage. Use **SIM - Choreo Constrained** and **SIM - Choreo Benchmark** as the two reference controllers. Start each in a fresh simulation at (2 m, 4 m, 0°) and enable Autonomous. No automatic hardware enablement or default-controller change.

## Model

The model distributes the loaded robot mass equally over the four driven wheels. For wheel acceleration a, motor torque is m × a × wheel radius / (4 × reduction). Resistance times motor current gives an additional 0.17837 V per m/s² at 100% scale. The selected 25% scale gives 0.04459 V per m/s². This ignores load transfer, rotating inertia, efficiency and drivetrain friction. Validate physical gains independently.

The 20 ms derivative uses signed wheel speeds in m/s after steering projection, cosine compensation and the traction guard. Each sequence has its own history. The first sample and stop command receive no additional voltage. The extra voltage joins the existing velocity term and proportional feedback in ModuleIOSim only. The real IO default delegates to the original velocity method. PathPlanner force feedforward remains unused.

## Reproduce

Run the short regression suite on Windows with Java 17.

```powershell
.\gradlew.bat test --tests "*ChoreoBenchmarkTest" --tests "*ConstrainedChoreoTest" --tests "*Feedforward*Test" --rerun-tasks --console=plain
```

Use the **Setpoint study** manual GitHub Actions workflow after merge for the full experiment. Alternatively, from the project root with Python 3.10+ and Java 17 on PATH:

```powershell
.\gradlew.bat benchmarkClasspath
python tools/benchmark_trials.py
python tools/benchmark_analysis.py
```

CSV files go under `build/benchmark`. Each trial launches a fresh JVM with the simulated Driver Station enabled. Camera random seeds are matched across modes within each block. Other simulator noise can vary. Selection uses ten trials per multiplier from 0 through 1.25 in 0.25 steps. Zero is a reference only. Choose the lowest mean motion RMS among nonzero groups that pass all 40 leg endpoints, steering and speed-step limits, and have no sampled brownouts. The workflow reports its winner without changing source code. Validation uses 30 new camera seeds per controller. Paired intervals use Student's t on within-seed differences. One run's four legs count as one observation.

Each stress case has five runs per mode. The 10 V and 11 V settings cap motor requests on top of MapleSim battery sag. They do not replace the battery model. Light/heavy and slick/grip vary simulated plant mass or traction only, leaving the control model at nominal values. Latency sets 80 ms average camera delay. Dropout rejects frames for 2 seconds starting at 8 seconds. Reversal overrides the first 400 ms with +3 then −3 m/s. Fast scales playback time and feedforward velocities to request about 5.5 m/s. The reference curves use velocity feedforward only.

## Read results

Graph `RealOutputs/Benchmark/Setpoints` in AdvantageScope. Modules 0–3 are front left, front right, back left, back right. RMS, P95, peak and wrapped yaw RMS use moving reference windows. The endpoint measurement follows a 400 ms hold. Overshoot is the largest positive projection past the endpoint on the final travel direction during that hold. Settling uses the worst time to enter and stay within 5 cm and 2° through the end of each hold, with −1 for an unsettled leg. Treat −1 as a sentinel when reading raw CSV. Steering command and wheel-step RMS include holds.

Drive electrical metrics are 50 Hz samples. Current sums absolute drive stator currents, energy integrates positive drive terminal power only, saturation counts module requests at or above the available voltage, and brownouts count sampled transitions to the voltage floor. These omit steering energy and may miss sub-cycle events. Per-camera latency and the physical current limits remain unverified. Software test success and the stricter performance promotion gates are independent.

## PR #13 results

[Study run](https://github.com/SupaflyGeorge/8817_Base/actions/runs/49137024763) · [All 300 trial rows](benchmarks/pr13-trials.csv)

The study ran on commit `708a314` using explicit multipliers. The candidate won the eligible nonzero sweep at 25%. Its average selection RMS was 4.86 cm. The faster 75%, 100% and 125% groups each exceeded 7 rad/s steering request RMS in at least one selection trial. Validation used only the selected 25% scale. Each trial drove four paths without resetting pose.

| Standard validation, 30 trials each | CONTROL | LIMITED | LIMITED+FF |
|---|---:|---:|---:|
| Mean tracking RMS, cm | 5.04 | 5.61 | 5.56 |
| Median tracking RMS, cm | 5.05 | 5.46 | 5.04 |
| Mean figure-eight peak, cm | 17.56 | 20.30 | 18.27 |
| Worst settled position, cm | 2.20 | 2.45 | 3.70 |
| Worst settled heading, degrees | 2.07 | 1.73 | 1.91 |
| Mean steering request RMS, rad/s | 11.31 | 6.40 | 6.45 |
| Mean measured steering RMS, rad/s | 6.86 | 4.97 | 5.04 |
| Mean signed wheel step RMS, m/s | 0.06562 | 0.06561 | 0.06341 |
| Mean positive drive energy estimate, J | 3069 | 3102 | 3049 |
| Leg endpoint passes | 119/120 | 120/120 | 120/120 |

**Keep CONTROL as default.** The mean paired difference in motion RMS for FF minus CONTROL was +0.52 cm (95% CI −0.46 to +1.50 cm). FF minus LIMITED was −0.04 cm (−1.00 to +0.92 cm). Both intervals include zero. FF seed 2027 reached 19.00 cm RMS. This observation was retained. The median alone hides the tail risk.

No FF validation run beat 4 cm RMS or 12 cm peak figure-eight error. Only 2/30 met the strict sub-centimeter endpoint goal across all four legs, 1/30 met sub-degree heading, 29/30 met steering RMS below 7 rad/s and 28/30 met wheel-step RMS at most 0.066 m/s. Both constrained groups held the hard steering and wheel-step limits throughout standard validation. All three groups had zero sampled brownout events.

### Stress results

Mean tracking RMS in cm, five trials per controller per condition. These are separate from the standard validation statistics.

| Condition | CONTROL | LIMITED | LIMITED+FF |
|---|---:|---:|---:|
| 11 V motor cap | 5.03 | 5.54 | 5.19 |
| 10 V motor cap | 5.05 | 5.56 | 4.97 |
| Friction 1.0 | 4.99 | 5.83 | 5.02 |
| Friction 1.4 | 5.02 | 5.66 | 5.24 |
| 65 kg | 5.67 | 6.70 | 5.92 |
| 50 kg | 4.44 | 6.02 | 4.83 |
| 80 ms latency | 5.22 | 6.14 | 5.21 |
| Dropout | 5.04 | 6.94 | 5.06 |
| Reversal | 7.03 | 8.68 | 6.80 |
| Accelerated playback | 26.11 | 43.32 | 41.94 |

Stress endpoints passed 198/200, 194/200 and 198/200 respectively. Both FF misses occurred at accelerated playback. Time compression also increases acceleration demand, so these results cannot isolate speed alone. Real-world validation remains necessary.
