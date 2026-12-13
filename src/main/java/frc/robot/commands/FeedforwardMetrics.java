package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.subsystems.drive.*;
import java.util.*;
import org.littletonrobotics.junction.Logger;

/** Per-command measurements. All electrical values are 50 Hz simulated drive samples. */
final class FeedforwardMetrics {
  private static final String ROOT = "Benchmark/Setpoints/";
  private static final String[] FIELDS = {"TargetMps", "VelocityVolts", "FeedbackVolts",
      "AccelerationVolts", "RequestedVolts", "AppliedVolts", "StatorAmps", "Saturated",
      "MeasuredMps", "SteerSpeedRadPerSec"};
  private final Map<String, Double> report = new LinkedHashMap<>();
  private final List<Double> errors = new ArrayList<>();
  private double yawSq, velocitySq, saturation, amps, peakAmps, joules, measuredSteer;
  private double settle = -1, worstSettle, overshoot, peakExtra;
  private int cycles, brownouts;
  private boolean low, unsettled;
  private Translation2d tangent;
  private final double[] previousAcceleration = new double[4];
  private final double[] previousAngle = new double[4];

  FeedforwardMetrics(String mode, double scale) {
    Logger.recordOutput(ROOT + "ControllerMode", mode);
    Logger.recordOutput(ROOT + "AccelerationGain", scale * AccelerationFeedforward.KA);
  }

  // Diagnostics only. Truth, measured speeds and supply saturation never feed the follower.
  void observe(String leg, double truth, double estimate, double t, double duration,
      Pose2d actual, Pose2d target, Pose2d estimated, MapleDriveSim sim, double requestMps) {
    report.putIfAbsent(leg + "LowResponseSeconds", 0.0);
    if (t <= duration && requestMps > 1.0) {
      double maxMeasured = 0;
      for (int i = 0; i < 4; i++) maxMeasured = Math.max(maxMeasured, Math.abs(sim.telemetry(i)[8]));
      if (maxMeasured < 0.25) report.merge(leg + "LowResponseSeconds", 0.02, Double::sum);
    }
    if (t > duration) {
      report.put(leg + "EstimatedEndpointM", estimate);
      report.put(leg + "EstimatorGapM",
          actual.getTranslation().getDistance(estimated.getTranslation()));
      report.put(leg + "FinalRequestMps", requestMps);
      double maxSpeed = 0;
      for (int i = 0; i < 4; i++) maxSpeed = Math.max(maxSpeed, Math.abs(sim.telemetry(i)[8]));
      report.put(leg + "FinalMaxWheelMps", maxSpeed);
      report.put(leg + "FinalEstimateYawErrorDeg",
          Math.abs(actual.getRotation().minus(estimated.getRotation()).getDegrees()));
      report.merge(leg + "HoldYawPeakDeg",
          Math.abs(actual.getRotation().minus(target.getRotation()).getDegrees()), Math::max);
    } else if (truth > report.getOrDefault(leg + "PeakM", -1.0)) {
      report.put(leg + "PeakM", truth);
      report.put(leg + "PeakTimeS", t);
      report.put(leg + "EstimatedAtPeakM", estimate);
      double saturated = 0;
      double lag = 0;
      for (int i = 0; i < 4; i++) {
        var a = sim.telemetry(i);
        saturated += a[7];
        lag = Math.max(lag, Math.abs(a[0] - a[8]));
      }
      report.put(leg + "SaturatedAtPeak", saturated);
      report.put(leg + "SpeedLagAtPeakMps", lag);
    }
  }

  void command(int i, double step, double angle, boolean first) {
    previousAcceleration[i] = first ? 0 : step / 0.02;
    previousAngle[i] = angle;
  }

  void read(MapleDriveSim sim, Pose2d actual, Pose2d target, double error,
      double t, double duration, boolean first) {
    double yaw = actual.getRotation().minus(target.getRotation()).getDegrees();
    if (first) {
      tangent = null;
      settle = -1;
    }
    if (t <= duration) {
      errors.add(error);
      yawSq += yaw * yaw;
    }
    if (t >= duration) {
      if (error > 0.05 || Math.abs(yaw) > 2) settle = -1;
      else if (settle < 0) settle = t - duration;
      if (tangent != null) {
        overshoot = Math.max(overshoot, actual.getTranslation().minus(target.getTranslation()).dot(tangent));
      }
    }
    double current = 0;
    for (int i = 0; i < 4; i++) {
      String key = ROOT + "Modules/" + i + "/";
      // These samples reflect the command that ran over the previous simulation tick.
      var a = sim.telemetry(i);
      Logger.recordOutput(key + "AccelerationMps2", previousAcceleration[i]);
      Logger.recordOutput(key + "TargetAngleRad", previousAngle[i]);
      for (int j = 0; j < a.length; j++) {
        if (!Double.isFinite(a[j])) throw new IllegalStateException("Non-finite " + FIELDS[j]);
        Logger.recordOutput(key + FIELDS[j], a[j]);
      }
      velocitySq += Math.pow(a[0] - a[8], 2);
      saturation += a[7];
      peakExtra = Math.max(peakExtra, Math.abs(a[3]));
      current += Math.abs(a[6]);
      joules += Math.max(0, a[5] * a[6]) * 0.02;
      measuredSteer += a[9] * a[9];
    }
    amps += current;
    peakAmps = Math.max(current, peakAmps);
    boolean brown = RobotController.getBatteryVoltage() <= RobotController.getBrownoutVoltage() + 1e-6;
    if (brown && !low) brownouts++;
    low = brown;
    cycles++;
  }

  void direction(double vx, double vy) {
    if (Math.hypot(vx, vy) > 0.01) tangent = new Translation2d(vx, vy).div(Math.hypot(vx, vy));
  }

  void finishLeg() {
    if (settle < 0) unsettled = true;
    else worstSettle = Math.max(worstSettle, settle);
  }

  void finish(double rms, double steer, double wheel, List<ChoreoBenchmark.Result> legs) {
    Collections.sort(errors);
    report.put("rms", rms);
    report.put("p95", errors.get((int) Math.ceil(0.95 * errors.size()) - 1));
    report.put("peak", errors.get(errors.size() - 1));
    report.put("eight", legs.get(3).peak());
    report.put("endpoint", legs.stream().mapToDouble(ChoreoBenchmark.Result::endpoint).max().orElseThrow());
    report.put("heading", legs.stream().mapToDouble(ChoreoBenchmark.Result::headingDeg).max().orElseThrow());
    report.put("yawRms", Math.sqrt(yawSq / errors.size()));
    report.put("steer", steer);
    report.put("maxSteer", legs.stream().mapToDouble(ChoreoBenchmark.Result::steerRate).max().orElseThrow());
    report.put("wheel", wheel);
    report.put("maxStep", legs.stream().mapToDouble(ChoreoBenchmark.Result::wheelStep).max().orElseThrow());
    report.put("measuredSteer", Math.sqrt(measuredSteer / (4 * cycles)));
    report.put("velocityRms", Math.sqrt(velocitySq / (4 * cycles)));
    report.put("overshoot", overshoot);
    report.put("settle", unsettled ? -1 : worstSettle);
    report.put("saturationPct", 100 * saturation / (4 * cycles));
    report.put("meanAmps", amps / cycles);
    report.put("peakAmps", peakAmps);
    report.put("driveJoules", joules);
    report.put("brownouts", (double) brownouts);
    report.put("peakExtraVolts", peakExtra);
    report.put("passes", (double) legs.stream().filter(ChoreoBenchmark.Result::pass).count());
    report.forEach((key, value) -> {
      if (!Double.isFinite(value)) throw new IllegalStateException("Invalid " + key);
      Logger.recordOutput(ROOT + key, value);
    });
  }

  Map<String, Double> report() { return Map.copyOf(report); }
}
