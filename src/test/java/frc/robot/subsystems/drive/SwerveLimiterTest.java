package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class SwerveLimiterTest {
  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize(500, 0));
  }

  private SwerveModuleState[] measured;

  private SwerveLimiter start(double speed, double degrees) {
    var states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = new SwerveModuleState(speed, Rotation2d.fromDegrees(degrees));
    }
    measured = states;
    return new SwerveLimiter(states);
  }

  @Test
  void turnsFromMeasuredAngleBeforeAccelerating() {
    var limiter = start(0, 10);
    var angle = Rotation2d.fromDegrees(10);
    double speed = 0;
    for (int tick = 0; tick < 80; tick++) {
      var state = limiter.generate(new ChassisSpeeds(0, 3, 0), 12, measured).moduleStates()[0];
      assertTrue(Math.abs(state.angle.minus(angle).getRadians())
          <= SwerveLimiter.STEER_RAD_PER_SEC * SwerveLimiter.DT + 1e-6);
      if (tick == 0) {
        assertTrue(state.angle.getDegrees() > 10);
        assertEquals(0, state.speedMetersPerSecond, 1e-6);
      }
      for (int i = 0; i < 4; i++) measured[i] = state;
      speed = state.speedMetersPerSecond;
      angle = state.angle;
    }
    assertEquals(90, angle.getDegrees(), 1e-5);
    assertEquals(3, speed, 1e-5);
  }

  @Test
  void limitsAccelerationReversalsAndLowVoltageSpeed() {
    var limiter = start(0, 0);
    var forward = new ChassisSpeeds(9, 0, 0);
    double first = limiter.generate(forward, 12, measured).robotRelativeSpeeds().vxMetersPerSecond;
    assertTrue(first > 0 && first <= RobotPhysics.WHEEL_COF * 9.81 * SwerveLimiter.DT + 1e-4);
    for (int i = 0; i < 100; i++) limiter.generate(forward, 9, measured);
    double speed = limiter.generate(forward, 9, measured).robotRelativeSpeeds().vxMetersPerSecond;
    assertEquals(5.85 * 9 / 12, speed, 0.01);
    double braking = limiter.generate(new ChassisSpeeds(-4, 0, 0), 9, measured)
        .robotRelativeSpeeds().vxMetersPerSecond;
    assertTrue(braking > 0 && braking < speed);
    assertEquals(0, start(0, 0).generate(new ChassisSpeeds(), 12, measured)
        .robotRelativeSpeeds().vxMetersPerSecond, 1e-8);
  }

  @Test
  void boundsFinalStepsOnMixedRequestsWithSteeringLag() {
    var limiter = start(0, 179);
    var last = measured;
    for (int tick = 0; tick < 250; tick++) {
      var request = new ChassisSpeeds(3 * Math.sin(tick * .13),
          2 * Math.cos(tick * .22), 4 * Math.sin(tick * .17));
      var next = limiter.generate(request, 11, measured).moduleStates();
      for (int i = 0; i < 4; i++) {
        double delta = next[i].angle.minus(last[i].angle).getRadians();
        assertTrue(Math.abs(delta) <= SwerveLimiter.STEER_RAD_PER_SEC * SwerveLimiter.DT + 1e-8);
        assertTrue(Math.abs(next[i].speedMetersPerSecond - last[i].speedMetersPerSecond)
            <= SwerveLimiter.MAX_STEP + 1e-8);
      }
      measured = last;
      last = next;
    }
  }
}
