# Driver navigation in simulation

Start the simulator, connect AdvantageScope in NetworkTables (AdvantageKit) mode and import the updated AdvantageScope-8817-3D.json layout. The 8817 Field tab shows the planned path in orange and the destination footprint in teal. The short line marks the intake end.

Enable Teleop on controller port 0. Center the sticks, hold the right stick button and tap one face button. Release both. These are approach positions in meters from the blue origin, rotated 180° around field center for red. Releasing the modifier does not cancel a trip.

| Button | Approach | Blue X, Y, yaw | Without modifier |
| --- | --- | --- | --- |
| A | Depot | 1.20, 5.96, 180° | Hold heading at 0° |
| B | Outpost | 1.15, 1.00, 180° | Reset heading in practice |
| X | Scoring | 2.30, 5.35, 150° | X-lock |
| Y | Tower | 1.98, 4.04, 180° | Reset estimates in practice |

Left-stick magnitude or right-stick X above 0.15, or RT above 0.5, cancels the assist. The command also exits when the driver loses control or after 12 seconds. It never activates the intake, drum or climber. Use RT for final hub tracking and feeding. The scoring pose is a staging location. LT can be used separately. Only the stowed bumper envelope is represented.

For SIM command composition use Navigation.to(drive, Navigation.Goal.DEPOT). The command owns drive. Completion can mean failure or timeout, so check position and mechanism readiness before continuing a scoring sequence. The chooser and Choreo auto routes are unchanged.

## Diagnostics and obstacles

Watch SmartDashboard Navigation/Status for Planning, Aligning, Arrived, Cancelled, Blocked or Timeout. Arrival requires six consecutive ticks with estimated translation error at most 3.5 cm, yaw error at most 2 degrees and slow chassis motion. See RealOutputs/Navigation/Target, Outline and FinalErrorMeters in AdvantageScope.

Publish an array of doubles to SmartDashboard/Navigation/Obstacles. Each group of four is minX, minY, maxX, maxY in absolute blue-origin meters. For example [2.15, 2.75, 2.45, 3.05] blocks the route north from (2.30, 1.10). Publish [] to clear it. Send changes only when a box moves significantly, since changes restart planning. Up to 16 boxes are accepted. Malformed boxes or a covered goal abort the trip. The simulator does not detect opponents automatically or create collision bodies for these boxes.

Run python tools/rebuilt_grid.py to rebuild the fixed grid. It includes end walls, towers, hubs and trench supports with clearance for rotation, and leaves the bumps traversable. The grid and AD* smoothing approximate clearance. Test actual routes before use. These controls are SIM only.
