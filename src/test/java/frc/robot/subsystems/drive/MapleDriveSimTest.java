package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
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
      assertEquals(1, inputs.odometryDrivePositionsRad.length);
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
    assertEquals(1, gyro.odometryYawPositions.length);
    assertTrue(Double.isFinite(gyro.yawPosition.getRadians()));
  }
}
