package frc.robot.commands;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.RobotPhysics;
import frc.robot.subsystems.drive.SwerveLimiter;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Locale;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Sampled reference demands only. No follower, vision, or simulated robot state. */
class TrajectoryFeasibilityTest {
  private static final double GRIP = RobotPhysics.WHEEL_COF * 9.80665;

  @BeforeAll
  static void initialize() {
    HAL.initialize(500, 0);
  }

  private static class Model {
    static final double RADIUS = TunerConstants.FrontLeft.WheelRadius;
    static final DCMotor MOTOR =
        DCMotor.getKrakenX60Foc(1).withReduction(TunerConstants.FrontLeft.DriveMotorGearRatio);
    static final double[] LIMITS = {
      GRIP, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond), SwerveLimiter.STEER_RAD_PER_SEC,
      RobotPhysics.MASS_KG * GRIP / 4, ModuleIOSim.DRIVE_LIMIT_AMPS, 12
    };
  }

  // Columns are COM acceleration, wheel speed, steering rate, contact force, current, voltage.
  private static double[] demand(SwerveSample s, double rate) {
    double c = Math.cos(s.heading);
    double h = Math.sin(s.heading);
    double vx = (c * s.vx + h * s.vy) * rate;
    double vy = (c * s.vy - h * s.vx) * rate;
    double ax = (c * s.ax + h * s.ay) * rate * rate;
    double ay = (c * s.ay - h * s.ax) * rate * rate;
    double w = s.omega * rate;
    double alpha = s.alpha * rate * rate;
    double[] peaks = {Math.hypot(ax, ay), 0, 0, 0, 0, 0};
    var modules = Drive.getModuleTranslations();
    double sumR2 = Arrays.stream(modules).mapToDouble(r -> r.getNorm() * r.getNorm()).sum();
    double momentScale = RobotPhysics.YAW_INERTIA_KG_M2 * alpha / sumR2;
    for (var r : modules) {
      double x = r.getX();
      double y = r.getY();
      double u = vx - w * y;
      double v = vy + w * x;
      double speed = Math.hypot(u, v);
      // Derivative in the rotating chassis frame.
      double du = ax + w * vy - alpha * y;
      double dv = ay - w * vx + alpha * x;
      double steer = speed < 0.05 ? 0 : Math.abs(u * dv - v * du) / (speed * speed);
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

  @Test
  void checksTranslationScalingAndRotatingFrame() {
    var straight = sample(1, 0, 2, 0);
    double[] normal = demand(straight, 1);
    double[] fast = demand(straight, 2);
    assertEquals(8, fast[0], 1e-9);
    assertEquals(2, fast[1], 1e-9);
    assertEquals(0, fast[2], 1e-9);
    assertEquals(2 * RobotPhysics.MASS_KG, fast[3], 1e-9);
    assertEquals(4 * normal[4], fast[4], 1e-9);
    assertTrue(fast[5] > normal[5]);
    assertEquals(0, demand(sample(0, 1, 0, 0), 1)[2], 1e-9);
    assertEquals(0, demand(sample(1, 1, 0, 1), 1)[2], 1e-9);
    assertEquals(2, demand(sample(1, 0, 0, 2), 1)[2], 1e-9);
    assertArrayEquals(new double[6], demand(sample(0, 0, 0, 0), 1), 1e-9);
  }

  private static SwerveSample sample(double vx, double omega, double ax, double ay) {
    return new SwerveSample(0, 0, 0, 0, vx, 0, omega, ax, ay, 0, new double[4], new double[4]);
  }

  @Test
  void comparesNormalAndFastReferences() throws IOException {
    var report = Path.of("build/reports/trajectory-feasibility.csv");
    Files.createDirectories(report.getParent());
    try (var csv = Files.newBufferedWriter(report)) {
      csv.write("path,rate,time_s,accel_mps2,speed_mps,steer_radps,force_N,current_A,voltage_V\n");
      var paths = ChoreoBenchmark.loadPaths();
      assertEquals(4, paths.size());
      for (var path : paths) {
        for (double rate : new double[] {1, ChoreoBenchmark.FAST_PLAYBACK}) {
          double[] peak = new double[6];
          int[] over = new int[6];
          double peakTime = 0;
          for (var s : path.samples()) {
            double[] values = demand(s, rate);
            double time = s.t / rate;
            csv.write(path.name() + "," + rate + "," + time);
            if (values[0] > peak[0]) peakTime = time;
            for (int i = 0; i < peak.length; i++) {
              assertTrue(Double.isFinite(values[i]), path.name());
              peak[i] = Math.max(peak[i], values[i]);
              if (values[i] > Model.LIMITS[i]) over[i]++;
              csv.write("," + values[i]);
            }
            csv.newLine();
          }
          System.out.printf(Locale.ROOT,
              "FEASIBILITY %s %.4fx accel=%.3f at %.3fs speed=%.3f steer=%.3f force=%.2f current=%.2f voltage=%.2f over=%s of %d%n",
              path.name(), rate, peak[0], peakTime, peak[1], peak[2], peak[3], peak[4], peak[5],
              Arrays.toString(over), path.samples().size());
          if (path.name().equals("BenchEight")) {
            assertEquals(rate > 1, peak[0] > GRIP);
          }
        }
      }
    }
  }
}
