# REBUILT match practice

Start the robot simulation, select an alliance and an auto in Auto Choices, and enable **Teleop**. Use a controller in port 0.

- **Start** runs a local timed match. The Driver Station stays in Teleop. Robot code locks out the sticks and runs the selected command for up to 20 s, waits 3 s, enables driving for 140 s, then allows 3 s for remaining fuel. Back or disabling exits to practice. Start from Final resets the field and starts another match.
- **SIM - Pickup and Score** includes three demo pieces and a vision-assisted scoring attempt. The opponent is represented by SmartDashboard Match/OpponentAutoFuel. The higher AUTO total is inactive first. A tie is random. R or B game data overrides this result.
- Reimport **AdvantageScope-8817-3D.json**. The hub outlines are logged trajectories. A white chase marks the first hub to go inactive. Watch the 3 s warning pulses, then the active hub switches. Inactive entries during the first 3 s still count. Later entries return through the four simulated outlets without points.
- Match/Seconds, NextChange, OurHubActive, Warning, Grace, InactiveFuel and Hub/Scored are under SmartDashboard. Match/Rumble logs requests for bump contact, landings and shift warnings. Actual vibration depends on joystick simulation support.
- Practice resets and jam injection are disabled during timed matches. LT collects, RT lines up and feeds, RB reverses and LB + RT selects manual shooting. Hubs still accept fuel while inactive. This is fuel-only scoring without tower points, fouls or opposing robots.

## Choreo paths

Export a blue-origin swerve route starting and ending at rest with a name like AutoDepot into src/main/deploy/choreo/AutoDepot.traj. Restart SIM and select SIM - AutoDepot. Single paths use their authored timestamps, flip automatically on red and accept IntakeOn and IntakeOff event markers. Leave time for the 0.40 s end hold. Built-in benchmark paths continue to use their previous timing. The local match runs commands while the simulated DS reports Teleop, so use the match phase rather than DS autonomous mode for custom match logic.

Rules reference: [2026 game manual](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf), sections 5.4, 6.4 and 6.5.
