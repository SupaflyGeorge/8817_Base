package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.*;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.vision.Vision;
import java.util.Collections;
import org.junit.jupiter.api.Test;

class CameraAimTest {
  @Test
  void turnsFromSidewaysWithSimulatedVisionAndScores() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.fromDegrees(90)));
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      var vision = new Vision(drive, sim);
      var intake = new IntakeIOSim(sim::pose);
      intake.setChassis(sim::pose3d, sim::fieldVelocity);
      intake.reset(Collections.nCopies(3, new Translation2d(2, 4.5)));
      var inputs = new IntakeIO.IntakeIOInputs();
      intake.setDeployed(true);
      intake.setRollerVolts(9);
      for (int n = 0; n < 60; n++) intake.updateInputs(inputs);
      intake.setRollerVolts(0);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      sim.step();
      drive.periodic();
      drive.setPose(sim.pose());
      HubAssist[] plan = new HubAssist[1];
      var cmd = DriveCommands.joystickDrive(drive, () -> 0, () -> 0, () -> 0, () -> plan[0]);
      cmd.initialize();
      for (int n = 0; n < 300 && inputs.scored < 3; n++) {
        SimHooks.stepTiming(0.02);
        sim.step();
        drive.periodic();
        vision.periodic();
        plan[0] = HubAssist.solve(drive.getPose(), drive.getChassisSpeeds(), false, vision.hasRecentPose());
        intake.trackHub(plan[0]);
        cmd.execute();
        intake.updateInputs(inputs);
      }
      cmd.end(false);
      System.out.printf("CAMERA shots=%d scored=%d yaw=%.2f plan=%s%n",
          inputs.shots, inputs.scored, sim.pose().getRotation().getDegrees(), plan[0]);
      assertEquals(3, inputs.scored);
    } finally {
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
