# 8817 Buccaneers in AdvantageScope

![Deployed intake and hopper](8817-preview.jpg)

1. Pull the project and launch simulation. No Blender installation is needed.
2. In AdvantageScope choose **App → Use Custom Assets Folder** and select the repository's **ascope** directory, one level above Robot_8817.
3. Export your current layout if needed. Choose **File → Import Layout** and open **AdvantageScope-8817-3D.json**. Connect via NT4 to localhost. Choose 2026 Field and Fuel if your installed names differ.
4. Run **SIM - Intake Pickup** for a three-piece demonstration. Switch to Teleop and point the rear drum at the hub manually.

| SIM input | Action |
| --- | --- |
| Hold LT | Deploy the front intake, extend the hopper and collect |
| Hold RT | Spin the rear drum and feed stored fuel |
| Hold LB | Raise hood and change the illustrative arc |
| Hold RB | Reverse and clear a jam, overriding both triggers |
| D-pad down / up | Restage the practice set / inject a jam |

The field uses Simulation/GroundTruth with Simulation/RobotComponents as a Component child. The array order is intake arms, outer roller, inner roller, sliding hopper, hopper roller, rear drum and hood. PracticePieces, HopperPieces and AirborneFuel are separate field-relative Fuel sources. Releasing LT stows the intake and retracts the hopper. The feeder turns during collection and scoring.

This is a photo-based approximation with the reported 28.75 by 33.75 inch footprint. The sliding motion, hood travel and piece arcs are visual estimates. RT follows the robot's negative X direction at release. No automatic aiming, hub detection, score counter, field collision model or hardware output is included. Landed practice pieces remain available for collection. The preview shows all six slots filled. Use Blender 4.3 and tools/build_8817.py only to regenerate GLBs.
