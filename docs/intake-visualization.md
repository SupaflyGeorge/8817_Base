# 8817 intake visualization

Start the SIM and connect AdvantageScope to localhost via NT4. Export your current layout first if you want to keep it. Use **File → Import Layout** and open **AdvantageScope-8817-Intake.json** from the repository root.

- **Pickup Field** follows the simulated chassis position. Select the 2026 Field if needed. The intake is an XZ mechanism overlay on the stock Crab Bot. The loose pieces and hopper contents are two separate Fuel layers. The practice pieces are independent of the static 2026 scenery.
- **Intake Side** shows the pivot, yellow roller spoke and six inventory bars. The top strip is gray while idle, teal for collecting, orange for reverse, yellow for full and red for a jam. The spoke shows sampled shaft angle and can alias at high speed.
- **Intake Telemetry** shows hopper count and pivot radians on the left, roller rad/s on the right.

Pick **SIM - Intake Pickup** in Auto Choices before enabling Autonomous. Look for three pieces to enter the hopper. In teleop D-pad down resets practice pieces, LT collects, D-pad up injects a jam and RB clears it and ejects. RT sends stored fuel out the rear in the 3D layout. Display travel takes 0.30 s after capture. The count updates immediately.

If your asset names differ, choose the installed 2026 field and Fuel variant. To recreate the field in an existing layout, add these under /RealOutputs/Simulation.

| Signal | Type |
| --- | --- |
| GroundTruth | Robot |
| IntakeView | Mechanism on the robot, XZ plane |
| PracticePieces | Game Piece, Fuel |
| HopperPieces | Game Piece, Fuel |

The same IntakeView signal works directly in a Mechanism tab. The overlay is schematic and uses provisional physical dimensions.
