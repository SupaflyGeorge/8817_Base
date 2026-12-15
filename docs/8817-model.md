# 8817 Buccaneers in AdvantageScope

![Deployed intake and hopper](8817-preview.jpg)

1. Pull the project and launch simulation. No Blender installation is needed.
2. In AdvantageScope choose **App → Use Custom Assets Folder** and select the repository's **ascope** directory, one level above Robot_8817.
3. Export your current layout if needed. Choose **File → Import Layout** and open **AdvantageScope-8817-3D.json**. Use **File → Connect to Simulator → NetworkTables (AdvantageKit)**. The model name remains **8817 Buccaneers**. Choose 2026 Field and Fuel if your installed names differ.
4. Run **SIM - Intake Pickup** for a three-piece demonstration. Switch to Teleop and point the rear drum at the hub manually.

| SIM input | Action |
| --- | --- |
| Hold LT | Deploy the front intake, extend the hopper and collect |
| Hold RT | Spin the rear drum and feed stored fuel |
| Hold LB | Raise hood and change the illustrative arc |
| Hold RB | Reverse and clear a jam, overriding both triggers |
| D-pad down / up | Restage the practice set / inject a jam |

The field uses Simulation/Robot3d with Simulation/RobotComponents as a Component child. The array order is intake arms, outer roller, inner roller, sliding hopper, feed roller, rear drum and hood. PracticePieces, HopperPieces and AirborneFuel are separate field-relative Fuel sources. Releasing LT stows the intake and retracts the hopper. The feeder turns during collection and scoring.

## CAD and simulation geometry

The Dumper Bot_OS_26 STEP assembly uses a 25 × 30 inch frame. With 3.75 inch bumpers on each side the nominal MapleSim footprint is 32.5 inches along X and 37.5 inches along Y. The intake faces +X. The model origin is on the carpet beneath the frame center. Module centers remain at ±9.875 and ±12.375 inches respectively.

The 127.5 lb loaded mass and 1.2 friction coefficient are estimates. The uniform rectangle estimate for yaw inertia is 7.657 kg m². Open the updated Choreo project and regenerate existing paths so their saved configuration and clearances reflect the new envelope. Previously generated samples are unchanged.

The asset contains 356 original CAD instances plus team numbers and five mirrored parts for the missing hopper side (panel, support and three bearings). Both walls travel on the same sliding component. The STEP floor and two loose fuel pieces were excluded. Colors, 156° arm travel, 180 mm slide and 24° hood travel are illustrative. The roller center defines the intake reach. MapleSim collides on the fixed bumper rectangle only. The extended arm and hopper do not add collision bodies. The old Blender script writes a separate legacy preview under build/legacy.

For a desktop check, enable Teleop, cycle LT and release, then hold RT. Confirm the rollers stay on the arms, the hopper slides back, and the rear drum rotates. Check the trajectory in both alliances before relying on obstacle clearance.
