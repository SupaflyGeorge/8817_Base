package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

/** Separate class so Gradle's forkEvery=1 gives each controller a fresh arena and HAL. */
class ConstrainedChoreoTest {
  @Test
  void correctsStraightResidualWithinOriginalHoldWindow() {
    var goal = new Pose2d(3.25, 4, Rotation2d.kZero);
    double residual = 0.05634899540648803;
    var estimate = new Pose2d(goal.getX() - residual, 4, Rotation2d.kZero);
    var request = new ChassisSpeeds(5 * residual, 0, 0);
    ChoreoBenchmark.refine(request, estimate, goal, 0.1, 0);
    assertEquals(7.5 * residual, request.vxMetersPerSecond, 1e-9);
    assertEquals(0, request.vyMetersPerSecond, 1e-9);
    assertEquals(0, request.omegaRadiansPerSecond, 1e-9);
  }

  @Test
  void tracksIdenticalRoutesWithGenerator() {
    ChoreoBenchmarkTest.runBenchmark(true);
  }
}
