# 8817 field practice

Launch simulation and reimport AdvantageScope-8817-3D.json. The robot source is now /RealOutputs/Simulation/Robot3d (Pose3d). Keep RobotComponents as a child. GroundTruth remains planar for odometry comparisons.

## Quick scoring drill

1. Select blue alliance and enable Teleop. D-pad Down stages three practice pieces. Hold LT and drive straight through them. Release LT and return to about X 1.0, Y 4.03 with heading 180 degrees. The rear faces the blue hub. Leave LB released.
2. Look for Hub/Aligned in SmartDashboard or /RealOutputs/Simulation/HubAligned in AdvantageScope. It predicts the center lane from the current pose. Edge pieces can still miss.
3. Hold RT through spin-up. A full row has three fuel, with narrower partial rows centered. Scored changes when a piece enters the hub, not at release. The Scoring tab graphs shots, scored, missed, inventory and accuracy. Hub/JustScored lights for 250 ms.
4. D-pad Left loads the MapleSim field. Both reset controls clear the practice totals. To try the lower blue bump, drive along Y 2.55 from X 3.2 to X 6.3. The hub at Y 4.03 is solid.

## Limits

Three lanes at 15 cm spacing are provisional. The total feed budget stays at 15.5 fuel per second. The SIM uses frozen-heading practice arcs. Counts use a downward center crossing on a level hexagon with an approximate 41.7 inch flat-to-flat width at 72 inches. No match activation rules, physical rim deflections or automatic aiming. The robot's elevation and tilt follow a wheel-sampled triangular surface. The underlying drivetrain remains planar with no slope-induced loss of speed or traction.

Geometry references are sections 5.4 and 5.5 of the [2026 game manual](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf) and MapleSim's Arena2026Rebuilt and RebuiltHub.
