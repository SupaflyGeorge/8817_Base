package frc.robot.commands;

import static frc.robot.commands.TrajectoryDemand.*;
import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.hal.HAL;
import frc.robot.subsystems.drive.RobotPhysics;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Locale;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Sampled reference demands only. No follower, vision, or simulated robot state. */
class TrajectoryFeasibilityTest {

  @BeforeAll
  static void initialize() {
    HAL.initialize(500, 0);
  }

  @Test
  void retimedLegsPreserveEndpointsAndRespectSampledLimits() {
    double total = 0;
    for (var path : ChoreoBenchmark.loadPaths()) {
      var plan = BenchmarkTiming.plan(path);
      total += plan.duration();
      assertTrue(plan.duration() >= path.getTotalTime() / ChoreoBenchmark.FAST_PLAYBACK - 1e-8);
      assertEquals(path.getInitialPose(false).orElseThrow(), plan.sample(0).getPose());
      assertEquals(path.getFinalPose(false).orElseThrow(), plan.sample(plan.duration() + 1).getPose());
      for (double t = 0; t < plan.duration(); t += 0.001) {
        var values = demand(plan.sample(t), 1);
        for (int i = 0; i < values.length; i++) {
          assertTrue(values[i] <= Model.LIMITS[i],
              path.name() + " t=" + t + " metric=" + i + " demand=" + values[i]);
        }
      }
    }
    assertTrue(total < 12);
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
