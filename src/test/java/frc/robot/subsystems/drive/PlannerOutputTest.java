package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.Test;

class PlannerOutputTest {
  @Test
  void comparesPlannerStreamWithDirectAndChoreoOutputs() {
    assertTrue(HAL.initialize(500, 0));
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    try {
      // Fixed feedback makes the command comparison independent of simulated traction noise.
      var io = new ModuleIO() {};
      var drive = new Drive(new GyroIO() {}, io, io, io, io);
      drive.periodic();
      var straight = new ChassisSpeeds(4, 0, 0);
      drive.runVelocity(straight);
      double direct = drive.copyTargets()[0].speedMetersPerSecond;
      drive.stop();
      var previous = drive.copyTargets();
      var reference = drive.newSimLimiter(true);
      var measured = reference.copyInitialStates();
      double step = 0, rate = 0;
      for (int tick = 0; tick < 80; tick++) {
        var request = tick < 25 ? straight : new ChassisSpeeds(-2, 1, 2);
        drive.runPlannerVelocity(request);
        var targets = drive.copyTargets();
        var expected = reference.generate(request, edu.wpi.first.wpilibj.RobotController.getBatteryVoltage(),
            measured).moduleStates();
        for (int i = 0; i < 4; ++i) {
          var s = targets[i];
          assertEquals(expected[i].speedMetersPerSecond, s.speedMetersPerSecond, 1e-8);
          assertEquals(expected[i].angle, s.angle);
          step = Math.max(step, Math.abs(s.speedMetersPerSecond - previous[i].speedMetersPerSecond));
          rate = Math.max(rate, Math.abs(s.angle.minus(previous[i].angle).getRadians()) / .02);
        }
        previous = targets;
        drive.periodic();
      }
      System.out.printf("PLANNER directStep=%.4f limitedPeakStep=%.4f peakSteer=%.3f%n", direct, step, rate);
      assertTrue(step > 0 && step <= SwerveLimiter.MAX_STEP + 1e-8 && step < direct);
      assertTrue(rate > 0 && rate <= SwerveLimiter.REFINED_STEER_RATE + 1e-8);
      drive.periodic(); // no update in the previous cycle
      for (var s : drive.copyTargets()) assertEquals(0, s.speedMetersPerSecond, 1e-8);
      for (int i = 0; i < 15; i++) drive.runPlannerVelocity(straight);
      drive.runPlannerVelocity(new ChassisSpeeds());
      for (var s : drive.copyTargets()) assertEquals(0, s.speedMetersPerSecond, 1e-8);
      drive.runPlannerVelocity(straight);
      assertTrue(drive.copyTargets()[0].speedMetersPerSecond <= SwerveLimiter.MAX_STEP + 1e-8);
    } finally {
      DriverStationSim.resetData();
    }
  }
}
