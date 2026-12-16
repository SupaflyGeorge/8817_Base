# Trench Double Swipe (simulation)

Select **SIM - Trench Double Swipe** under Auto Choices. Use Autonomous directly or press Start once in simulated Teleop for a timed match. The simulation sets the first pose and loads eight fuel. Red rotates the blue route by 180 degrees.

| Choreo path | Motion | Blue pickup endpoint (m) |
| --- | --- | --- |
| TrenchFirst | 6.48 s | (8.46, 4.92) |
| TrenchSecond | 7.96 s | (8.93, 6.04) |

Start at (3.48, 7.30) facing downfield. Each pass exits under the depot-side trench, deploys the intake at x = 5.50, stows after the swipe and returns over the bump to (3.10, 5.50). The rear drum spins up on approach. Fuel can leave only after the stationary, power and alignment checks pass.

The second path starts at the scoring pose without resetting odometry or replenishing fuel. It requires an empty hopper, less than 25 cm of estimated return error and at least 10.61 s remaining for the full path (path, 0.20 s hold and 2.45 s unload reserve). The robot can depart once the final piece leaves the drum. Airborne fuel continues to score independently. The final unload waits for flight completion. The routine stops at 20 s. An interrupted or delayed approach can leave only the first score.

Reimport AdvantageScope-8817-3D.json. In Auto Cycles, FirstSwipe excludes the preloads and Neutral shows the second pickup. Check Cycle/Phase and Cycle/Scored alongside the field view.

Open src/main/deploy/choreo/8817/8817.chor to edit the paths. Keep the shared pose and IntakeOn and IntakeOff markers. The checked-in paths use quintic samples. Desktop regeneration changes timing. Running python tools/generate_cycle_seeds.py --trench from the repository root overwrites all three trench files.

Run the regression from PowerShell with `.\gradlew.bat test --tests "*TrenchSwipeTest" --tests "*AdaptiveCycleTest" --rerun-tasks --console=plain`. The trench test checks actual chassis height, two trench passes, stationary scoring and both unloads. Verify physical trench clearance on the real robot separately. The simulation uses planar obstacles and a modeled bump.

## Second trip diagnostics

Check SmartDashboard or AdvantageScope under Cycle/Decision. DecisionRemaining (seconds) and DecisionErrorMeters are captured at the choice and reset on each start. Pending means the first handoff has not happened. Check Cycle/Phase for cancellation, deadline, or an empty second pickup.

- Full selects TrenchSecond with 10.61 s or more left.
- Short selects TrenchShort with 9.77 to under 10.61 s left. It turns back 1.06 m earlier and still returns over the bump.
- TooLate keeps the robot home. Both paths reserve 2.45 s to score plus a 0.20 s hold. Timing is computed from the loaded trajectories.
- ReturnError means the estimated return error was at least 25 cm. Recovery starts at the same threshold on the first return.
- HopperNotEmpty means the first unload did not clear the hopper.

Depot + Neutral also departs on the last release when eligible. It has only the full second path. All routines keep the stationary feed gate and the 20 s deadline.
