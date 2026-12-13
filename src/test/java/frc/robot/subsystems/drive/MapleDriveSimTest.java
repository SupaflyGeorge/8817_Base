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
    var gyro = new GyroIO.GyroIOInputs();
    sim.updateInputs(gyro);
    assertTrue(gyro.connected);
    assertEquals(1, gyro.odometryYawPositions.length);
    assertTrue(Double.isFinite(gyro.yawPosition.getRadians()));
  }
}
