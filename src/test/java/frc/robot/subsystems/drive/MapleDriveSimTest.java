package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class MapleDriveSimTest {
  @Test
  void commandsMoveChassisAndReturnEncoderAndGyroSamples() {
    assertTrue(HAL.initialize(500, 0));
    var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero));
    var inputs = new ModuleIO.ModuleIOInputs();
    for (int tick = 0; tick < 125; tick++) {
      for (int i = 0; i < 4; i++) {
        sim.module(i).setTurnPosition(Rotation2d.kZero);
        sim.module(i).setDriveVelocity(tick < 75 ? 0 : 20);
      }
      sim.step();
    }
    assertTrue(sim.pose().getX() > 2.4, "Expected forward motion, got " + sim.pose());
    for (int i = 0; i < 4; i++) {
      sim.module(i).updateInputs(inputs);
      assertTrue(inputs.drivePositionRad > 5);
      assertEquals(5, inputs.odometryDrivePositionsRad.length);
      var batch = new GyroIO.GyroIOInputs();
      sim.updateInputs(batch);
      assertArrayEquals(batch.odometryYawTimestamps, inputs.odometryTimestamps);
      assertEquals(5, inputs.odometryTurnPositions.length);
      assertEquals(inputs.drivePositionRad, inputs.odometryDrivePositionsRad[4], 1e-8);
      assertEquals(inputs.turnPosition, inputs.odometryTurnPositions[4]);
      assertEquals(batch.yawPosition, batch.odometryYawPositions[4]);
      for (int j = 1; j < 5; j++) {
        assertEquals(0.004, inputs.odometryTimestamps[j] - inputs.odometryTimestamps[j - 1], 1e-8);
        assertTrue(inputs.odometryDrivePositionsRad[j] > inputs.odometryDrivePositionsRad[j - 1]);
      }
    }
    // A straight-only smoke test never exercises the steering motor.
    for (int tick = 0; tick < 3000; tick++) {
      double angle = tick < 100 ? 90 : tick < 200 ? -45 : 0;
      for (int i = 0; i < 4; i++) {
        var module = sim.module(i);
        if (tick < 300) {
          module.setDriveVelocity(0);
          module.setTurnPosition(Rotation2d.fromDegrees(angle));
        } else {
          module.setDriveOpenLoop(0);
          module.setTurnOpenLoop(0);
        }
      }
      sim.step();
      assertTrue(Double.isFinite(sim.pose().getX()) && Double.isFinite(sim.pose().getY()));
      for (int i = 0; i < 4; i++) {
        sim.module(i).updateInputs(inputs);
        assertTrue(Double.isFinite(inputs.driveVelocityRadPerSec));
        assertTrue(Double.isFinite(inputs.turnPosition.getRadians()));
        assertTrue(Math.abs(inputs.turnVelocityRadPerSec) < 60, "Unphysical steering speed");
        if (tick == 99 || tick == 199 || tick == 299) {
          assertEquals(0, inputs.turnPosition.minus(Rotation2d.fromDegrees(angle)).getDegrees(), 3);
        }
      }
    }
    var gyro = new GyroIO.GyroIOInputs();
    sim.updateInputs(gyro);
    assertTrue(gyro.connected);
    assertEquals(5, gyro.odometryYawPositions.length);
    sim.resetBaseline();
    assertEquals(sim.pose(), sim.baselinePose());
    assertTrue(Double.isFinite(gyro.yawPosition.getRadians()));

    // Exercise the chassis directly before testing joystick commands.
    var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
    drive.periodic();
    var start = sim.pose();
    drive.setPose(start);
    for (int tick = 0; tick < 50; tick++) {
      drive.runVelocity(new ChassisSpeeds(0, 0, -1.5));
      sim.step();
      drive.periodic();
    }
    double actual = sim.pose().getRotation().minus(start.getRotation()).getDegrees();
    double estimated = drive.getRotation().minus(start.getRotation()).getDegrees();
    assertTrue(actual < -30, "MapleSim clockwise angle: " + actual);
    assertEquals(actual, estimated, 8.0, "Estimated turn should follow the simulated chassis");

    var controller = new edu.wpi.first.wpilibj.XboxController(0);
    var joystick = new edu.wpi.first.wpilibj.simulation.XboxControllerSim(controller);
    var command = frc.robot.commands.DriveCommands.joystickDrive(
        drive, () -> -controller.getLeftY(), () -> -controller.getLeftX(), () -> -controller.getRightX());
    for (double stick : new double[] {0.5, 1.0, -0.5, -1.0}) {
      joystick.setRightX(0);
      joystick.notifyNewData();
      edu.wpi.first.wpilibj.DriverStation.refreshData();
      for (int tick = 0; tick < 50; tick++) {
        command.execute();
        sim.step();
        drive.periodic();
      }
      joystick.setRightX(stick);
      joystick.notifyNewData();
      edu.wpi.first.wpilibj.DriverStation.refreshData();
      assertEquals(stick, controller.getRightX(), 0.01);
      double turn = 0;
      double odometry = 0;
      for (int tick = 0; tick < 50; tick++) {
        var before = sim.pose().getRotation();
        var estimate = drive.getRotation();
        command.execute();
        sim.step();
        drive.periodic();
        turn += sim.pose().getRotation().minus(before).getRadians();
        odometry += drive.getRotation().minus(estimate).getRadians();
      }
      assertTrue(-Math.signum(stick) * turn > 1, "Stick " + stick + " produced " + turn);
      assertTrue(-Math.signum(stick) * odometry > 1, "Estimated turn " + odometry);
    }
  }
}
