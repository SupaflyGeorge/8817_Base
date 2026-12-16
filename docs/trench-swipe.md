# Trench Double Swipe (simulation)

Select **SIM - Trench Double Swipe** under Auto Choices. Use Autonomous directly or press Start once in simulated Teleop for a timed match. The simulation sets the first pose and loads eight fuel. Red rotates the blue route by 180 degrees.

| Choreo path | Authored motion | Blue pickup endpoint (m) |
| --- | --- | --- |
| TrenchFirst | 7.08 s | (8.06, 4.85) |
| TrenchSecond | 8.28 s | (8.32, 5.81) |

Start at (3.48, 7.30) facing downfield. Each pass exits under the depot-side trench, deploys the intake at x = 5.50, stows after the swipe and returns over the bump to (3.10, 5.50). The rear drum spins up on approach. Fuel can leave only after the stationary, power and alignment checks pass.

The second path starts without resetting odometry or replenishing fuel. The robot can depart once the last piece leaves the drum. Airborne fuel continues to score independently. Both paths run even when the first unload takes longer than expected. Each release restarts a six-second stall timer. The final unload waits for flight completion. A jam or prolonged loss of vision can still end an unload early.

The SIM follower speeds up transit outside the pickup interval and adjusts marker times. The Choreo files retain their original timestamps. Check Cycle/SecondStart, Cycle/PeakSpeedMps and Cycle/Overtime in AdvantageScope. In local matches both this routine and Depot + Neutral can run beyond 20 seconds, extending practice and including overtime fuel in the practice total. Back or Disable cancels the run.

Reimport AdvantageScope-8817-3D.json. In Auto Cycles, FirstSwipe excludes the preloads and Neutral shows the second pickup. Check Cycle/Phase and Cycle/Scored alongside the field view.

Open src/main/deploy/choreo/8817/8817.chor to edit the paths. Keep the shared pose and IntakeOn and IntakeOff markers. The checked-in paths use quintic samples. Desktop regeneration changes timing. Running python tools/generate_cycle_seeds.py --trench from the repository root overwrites both trench files.

Run the regression from PowerShell with `.\gradlew.bat test --tests "*TrenchSwipeTest" --tests "*AdaptiveCycleTest" --rerun-tasks --console=plain`. The trench test checks actual chassis height, two trench passes, stationary scoring and both unloads. Verify physical trench clearance on the real robot separately. The simulation uses planar obstacles and a modeled bump.

## Comparing fuel collection

With eight preloads, 50 scored requires at least 42 pickups. The first swipe angles into the pack and the second follows the outer row. Both IntakeOff markers are 0.26 s after the turnaround in authored time. Depot + Neutral uses a diagonal neutral pass with IntakeOn 0.28 s before entry and IntakeOff 0.40 s after reversal. Keep the offsets when regenerating.

The regression prints FUEL20 lines. The scored column counts hub entries through 20 s, including preloads. The final column includes overtime. Use the CYCLE line for pickups on each leg. Separate the four normal trials per routine from the final displacement and delay tests.
