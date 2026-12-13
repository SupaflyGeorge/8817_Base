package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class RefinedHeadingTest {
  @Test
  void boundsAngularLeadAndRemovesItAtRest() {
    var pose = new Pose2d();
    var speeds = new ChassisSpeeds();
    ChoreoBenchmark.refine(speeds, pose, pose, -1, -10);
    assertEquals(-0.15, speeds.omegaRadiansPerSecond, 1e-9);
    ChoreoBenchmark.refine(speeds, pose, pose, 0, 10);
    assertEquals(0, speeds.omegaRadiansPerSecond, 1e-9);
  }

  @Test
  void wrapsHeadingAndKeepsTranslationUntilHold() {
    var start = new Pose2d(0, 0, Rotation2d.fromDegrees(179));
    var end = new Pose2d(0.01, 0, Rotation2d.fromDegrees(-179));
    var speeds = new ChassisSpeeds(1, 1, 0);
    ChoreoBenchmark.refine(speeds, start, end, -0.3, 0);
    assertEquals(0, speeds.omegaRadiansPerSecond, 1e-9);
    ChoreoBenchmark.refine(speeds, start, end, -0.1, 0);
    assertEquals(Math.toRadians(4), speeds.omegaRadiansPerSecond, 1e-9);
    assertEquals(1, speeds.vxMetersPerSecond);
    ChoreoBenchmark.refine(speeds, start, end, 0, 0);
    assertEquals(Math.toRadians(12), speeds.omegaRadiansPerSecond, 1e-9);
    assertEquals(0, speeds.vxMetersPerSecond);
    assertEquals(0, speeds.vyMetersPerSecond);
    ChoreoBenchmark.refine(speeds, start, start, 0.1, 0);
    assertEquals(0, speeds.omegaRadiansPerSecond);
  }
}
