package frc.robot.commands;

import static edu.wpi.first.units.Units.MetersPerSecond;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.RobotPhysics;
import frc.robot.subsystems.drive.SwerveLimiter;
import java.util.Arrays;

/** Reference limits for the simulation benchmark only. */
final class TrajectoryDemand {
  static final double GRIP = RobotPhysics.WHEEL_COF * 9.80665;
  private static final edu.wpi.first.math.geometry.Translation2d[] MODULES = Drive.getModuleTranslations();
  private static final double SUM_R2 =
      Arrays.stream(MODULES).mapToDouble(r -> r.getNorm() * r.getNorm()).sum();

  static class Model {
    static final double RADIUS = TunerConstants.FrontLeft.WheelRadius;
    static final DCMotor MOTOR =
        DCMotor.getKrakenX60Foc(1).withReduction(TunerConstants.FrontLeft.DriveMotorGearRatio);
    static final double[] LIMITS = {
      GRIP, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond), SwerveLimiter.STEER_RAD_PER_SEC,
      RobotPhysics.MASS_KG * GRIP / 4, ModuleIOSim.DRIVE_LIMIT_AMPS, 12
    };
  }

  // Columns are COM acceleration, wheel speed, steering rate, contact force, current, voltage.
  static double[] demand(SwerveSample s, double rate) {
    return demand(s, rate, 0, 0.05);
  }

  static double[] demand(SwerveSample s, double rate, double rateDot, double steeringThreshold) {
    double c = Math.cos(s.heading);
    double h = Math.sin(s.heading);
    double vx = (c * s.vx + h * s.vy) * rate;
    double vy = (c * s.vy - h * s.vx) * rate;
    double ax = (c * s.ax + h * s.ay) * rate * rate;
    double ay = (c * s.ay - h * s.ax) * rate * rate;
    ax += (c * s.vx + h * s.vy) * rateDot;
    ay += (c * s.vy - h * s.vx) * rateDot;
    double w = s.omega * rate;
    double alpha = s.alpha * rate * rate + s.omega * rateDot;
    double[] peaks = {Math.hypot(ax, ay), 0, 0, 0, 0, 0};
    double momentScale = RobotPhysics.YAW_INERTIA_KG_M2 * alpha / SUM_R2;
    for (var r : MODULES) {
      double x = r.getX();
      double y = r.getY();
      double u = vx - w * y;
      double v = vy + w * x;
      double speed = Math.hypot(u, v);
      // Derivative in the rotating chassis frame.
      double du = ax + w * vy - alpha * y;
      double dv = ay - w * vx + alpha * x;
      double steer = speed < steeringThreshold ? 0 : Math.abs(u * dv - v * du) / (speed * speed);
      // Equal translation shares plus a tangential yaw couple on a symmetric chassis.
      double fx = RobotPhysics.MASS_KG * ax / 4 - momentScale * y;
      double fy = RobotPhysics.MASS_KG * ay / 4 + momentScale * x;
      double force = Math.hypot(fx, fy);
      double longitudinal = speed < 1e-9 ? force : (fx * u + fy * v) / speed;
      double torque = longitudinal * Model.RADIUS;
      peaks[1] = Math.max(peaks[1], speed);
      peaks[2] = Math.max(peaks[2], steer);
      peaks[3] = Math.max(peaks[3], force);
      peaks[4] = Math.max(peaks[4], Math.abs(Model.MOTOR.getCurrent(torque)));
      peaks[5] = Math.max(peaks[5], Math.abs(Model.MOTOR.getVoltage(torque, speed / Model.RADIUS)));
    }
    return peaks;
  }

}
