# First drive in Choreo 2026

1. In Choreo use **Open Project** and select **src/main/deploy/choreo/8817/8817.chor**. Choose **AutoFirstDrive**. Keep the separate Bench files in the parent directory out of the editor.
2. Select the last waypoint. Change X from 3.25 m to 3.00 m. Leave Y at 4 m, heading at 0 degrees and both StopPoint constraints in place. The path now travels 1 m toward the center of the field from the blue side.
3. Generate the trajectory and save the project. Let generation finish before starting the simulator. The editor writes the .traj next to the .chor. No separate export or hand-edited Java is needed.
4. From the robot project run `.\gradlew.bat simulateJava`. Select Blue and **SIM - 8817/AutoFirstDrive** in Auto Choices. Enable Autonomous for a standalone run. In AdvantageScope check Simulation/GroundTruth near (3.00, 4.00) with heading 0. The controller places the chassis at the starting pose once.
5. New routes need names starting with Auto, a stopped start and finish, and blue-origin coordinates. Restart SIM after each generation. For a timed run enable Teleop and press Start. IntakeOn and IntakeOff are the supported event names.

The included preview samples come from the existing 1.25 m BenchStraight fixture. The numeric waypoint snapshot lets the editor render the preview. Regenerate in Choreo before testing your edited route. The project uses the simulator's geometry and estimated 127.5 lb loaded mass. Bumper extents follow the Dumper CAD. Rectangular inertia and 1.2 carpet friction are estimates. Motor speed is 5800 rpm and torque is estimated at 1.552 N m from the Kraken X60 FOC model at 80 A. Validate before hardware use.
