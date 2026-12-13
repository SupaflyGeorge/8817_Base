package frc.robot.commands;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.subsystems.drive.SwerveLimiter;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.MapleDriveSim;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.littletonrobotics.junction.Logger;

/** Fixed blue-origin SIM benchmark. Ground truth is used only to score tracking. */
public final class ChoreoBenchmark extends Command {
  static final List<String> ROUTES =
      List.of("BenchStraight", "BenchSCurve", "BenchRotate", "BenchEight");
  private static final String ROOT = "Choreo/";
  private static final double SETTLE_SECONDS = 0.40;
  private final Drive drive;
  private final MapleDriveSim sim;
  private final Timer timer = new Timer();
  private List<Trajectory<SwerveSample>> paths;
  private final List<Result> results = new ArrayList<>();
  private int index, samples;
  private double truthSquares, estimatedSquares, peak;
  private boolean finished;
  private final boolean constrained;
  private final double scale;
  private final String mode;
  private FeedforwardMetrics metrics;
  static final double FAST_PLAYBACK = 5.5 / 3.75125;
  private double playback = 1;
  private boolean reverse;
  private boolean retimed, refined;
  private List<BenchmarkTiming> timings;
  void stress(String condition) {
    playback = condition.equals("fast") ? FAST_PLAYBACK : 1;
    refined = condition.equals("refined");
    retimed = refined || condition.equals("retimed");
    reverse = condition.equals("reversal");
  }
  FeedforwardMetrics metrics() { return metrics; }
  private SwerveLimiter limiter;
  private SwerveModuleState[] previousTargets;
  private double peakSteerRate, peakWheelStep;
  private double steeringSquares, wheelStepSquares, trackingSquares;
  private int transitions, trackingSamples;

  record Result(String name, double rms, double estimatedRms, double peak,
      double endpoint, double headingDeg, double steerRate, double wheelStep) {
    boolean pass() {
      return endpoint < 0.05 && headingDeg < 2;
    }
  }

  public ChoreoBenchmark(Drive drive, MapleDriveSim sim) {
    this(drive, sim, false);
  }

  public ChoreoBenchmark(Drive drive, MapleDriveSim sim, boolean constrained) {
    this(drive, sim, constrained, 0);
  }

  public ChoreoBenchmark(Drive drive, MapleDriveSim sim, boolean constrained, double scale) {
    this.scale = frc.robot.subsystems.drive.AccelerationFeedforward.checked(scale);
    if (!constrained && scale != 0) throw new IllegalArgumentException("FF requires limiter");
    mode = scale > 0 ? "LIMITED+FF" : (constrained ? "LIMITED" : "CONTROL");
    this.constrained = constrained;
    this.drive = drive;
    this.sim = sim;
    addRequirements(drive);
  }

  List<Result> results() {
    return List.copyOf(results);
  }

  static List<Trajectory<SwerveSample>> loadPaths() {
    List<Trajectory<SwerveSample>> all = new ArrayList<>();
    for (String name : ROUTES) {
      var path = Choreo.<SwerveSample>loadTrajectory(name)
          .orElseThrow(() -> new IllegalArgumentException("Missing trajectory " + name));
      if (path.samples().size() < 2 || !(path.getTotalTime() > 0)) {
        throw new IllegalArgumentException("Empty trajectory " + name);
      }
      if (!all.isEmpty() && !near(all.get(all.size() - 1).getFinalPose(false).orElseThrow(),
          path.getInitialPose(false).orElseThrow(), 0.001, 0.1)) {
        throw new IllegalArgumentException("Discontinuous start at " + name);
      }
      all.add(path);
    }
    return all;
  }

  private static boolean near(Pose2d a, Pose2d b, double meters, double degrees) {
    return distance(a, b) <= meters
        && Math.abs(a.getRotation().minus(b.getRotation()).getDegrees()) <= degrees;
  }

  private static double distance(Pose2d a, Pose2d b) {
    return a.getTranslation().getDistance(b.getTranslation());
  }

  static ChassisSpeeds follow(Pose2d pose, SwerveSample ref) {
    var target = ref.getPose();
    double vx = ref.vx + 5.0 * (target.getX() - pose.getX());
    double vy = ref.vy + 5.0 * (target.getY() - pose.getY());
    double omega = ref.omega + 5.0 * target.getRotation().minus(pose.getRotation()).getRadians();
    return ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, MathUtil.clamp(omega, -5, 5),
        pose.getRotation());
  }

  /** Ramp heading feedback through the last 200 ms. Suppress tiny hold corrections only at rest. */
  static void refine(ChassisSpeeds request, Pose2d estimate, Pose2d goal, double sinceEnd, double alpha) {
    double error = goal.getRotation().minus(estimate.getRotation()).getRadians();
    double blend = MathUtil.clamp(1 + sinceEnd / 0.20, 0, 1);
    // Lead the angular velocity by two control ticks during motion. No feedforward in hold.
    double lead = sinceEnd < 0 ? MathUtil.clamp(0.04 * alpha, -0.15, 0.15) : 0;
    request.omegaRadiansPerSecond =
        MathUtil.clamp(request.omegaRadiansPerSecond + lead + 4 * blend * error, -5, 5);
    if (sinceEnd >= 0 && Math.abs(error) < Math.toRadians(0.25)) request.omegaRadiansPerSecond = 0;
    if (sinceEnd >= 0) {
      // Increase position feedback smoothly as motion ends, with a small noise floor.
      double gain = 1 + 0.5 * MathUtil.clamp(sinceEnd / 0.10, 0, 1);
      request.vxMetersPerSecond *= gain;
      request.vyMetersPerSecond *= gain;
      if (distance(estimate, goal) < 0.012) {
        request.vxMetersPerSecond = 0;
        request.vyMetersPerSecond = 0;
      }
    }
  }

  @Override
  public void initialize() {
    drive.stop();
    metrics = new FeedforwardMetrics(mode, scale);
    results.clear();
    steeringSquares = wheelStepSquares = trackingSquares = 0;
    transitions = trackingSamples = 0;
    finished = false;
    index = 0;
    Logger.recordOutput(ROOT + "Passed", false);
    try {
      paths = loadPaths();
      if (retimed) timings = paths.stream().map(BenchmarkTiming::plan).toList();
      var start = paths.get(0).getInitialPose(false).orElseThrow();
      if (!near(start, drive.getPose(), 0.25, 10)) {
        throw new IllegalStateException("Restart simulation at (2, 4, 0 deg) before running");
      }
      limiter = constrained ? drive.newSimLimiter(refined) : null;
      previousTargets = constrained ? limiter.copyInitialStates() : drive.copyTargets();
      Logger.recordOutput(ROOT + "Constrained", constrained);
      beginLeg();
    } catch (RuntimeException ex) {
      finished = true;
      Logger.recordOutput(ROOT + "Status", "Aborted: " + ex.getMessage());
      System.err.println("Choreo benchmark aborted: " + ex.getMessage());
    }
  }

  private void beginLeg() {
    peakSteerRate = peakWheelStep = 0;
    samples = 0;
    truthSquares = estimatedSquares = peak = 0;
    var path = paths.get(index);
    Logger.recordOutput(ROOT + "Status", path.name());
    Logger.recordOutput("Odometry/Trajectory", path.getPoses());
    timer.restart();
  }

  @Override
  public void execute() {
    if (finished) return;
    var path = paths.get(index);
    double t = timer.get();
    double duration = path.getTotalTime() / playback;
    var ref = path.sampleAt(Math.min(t * playback, path.getTotalTime()), false).orElseThrow();
    if (retimed) {
      var timing = timings.get(index);
      duration = timing.duration();
      ref = timing.sample(t);
    } else if (playback != 1) {
      ref = new SwerveSample(t, ref.x, ref.y, ref.heading, ref.vx * playback, ref.vy * playback,
          ref.omega * playback, 0, 0, 0, new double[4], new double[4]);
    }
    // Return to the same point after a brief signed speed reversal during the straight.
    if (reverse && index == 0 && t < 0.4) {
      ref = new SwerveSample(t, 2 + 3 * Math.min(t, 0.4 - t), 4, 0,
          t < 0.2 ? 3 : -3, 0, 0, 0, 0, 0, new double[4], new double[4]);
    }
    var target = ref.getPose();
    Pose2d actual = sim.pose();
    Pose2d estimated = drive.getPose();
    double truthError = distance(target, actual);
    double estimatedError = distance(target, estimated);
    Logger.recordOutput("Odometry/TrajectorySetpoint", target);
    Logger.recordOutput(ROOT + "TruthErrorMeters", truthError);
    Logger.recordOutput(ROOT + "EstimatedErrorMeters", estimatedError);
    var request = follow(estimated, ref);
    if (refined) {
      refine(request, estimated, target, t - duration, ref.alpha);
    } else if (constrained && t >= duration - 0.20) {
      // Ramp heading authority into the hold without adding angular acceleration feedforward.
      refine(request, estimated, target, t - duration, 0);
    }

    metrics.read(sim, actual, target, truthError, t, duration, samples == 0);
    metrics.direction(ref.vx, ref.vy);
    metrics.observe(path.name(), truthError, estimatedError, t, duration, actual, target, estimated,
        sim, Math.hypot(request.vxMetersPerSecond, request.vyMetersPerSecond));
    if (constrained) drive.runConstrained(request, limiter, scale);
    else drive.runVelocity(request);
    var targets = drive.copyTargets();
    for (int i = 0; i < targets.length; i++) {
      double angleStep = targets[i].angle.minus(previousTargets[i].angle).getRadians();
      double rate = angleStep / 0.020;
      double step = targets[i].speedMetersPerSecond - previousTargets[i].speedMetersPerSecond;
      peakSteerRate = Math.max(peakSteerRate, Math.abs(rate));
      peakWheelStep = Math.max(peakWheelStep, Math.abs(step));
      metrics.command(i, step, targets[i].angle.getRadians(), transitions < 4);
      steeringSquares += rate * rate;
      wheelStepSquares += step * step;
      transitions++;
    }
    previousTargets = targets;
    if (t <= duration) {
      samples++;
      trackingSamples++;
      trackingSquares += truthError * truthError;
      truthSquares += truthError * truthError;
      estimatedSquares += estimatedError * estimatedError;
      peak = Math.max(peak, truthError);
    }
    if (t < duration + SETTLE_SECONDS) return;
    double angle = Math.abs(target.getRotation().minus(actual.getRotation()).getDegrees());
    var r = new Result(path.name(), Math.sqrt(truthSquares / samples),
        Math.sqrt(estimatedSquares / samples), peak, truthError, angle, peakSteerRate, peakWheelStep);
    results.add(r);
    metrics.finishLeg();
    String key = ROOT + path.name() + "/";
    Logger.recordOutput(key + "RmsMeters", r.rms());
    Logger.recordOutput(key + "EstimatedRmsMeters", r.estimatedRms());
    Logger.recordOutput(key + "PeakMeters", peak);
    Logger.recordOutput(key + "EndpointMeters", truthError);
    Logger.recordOutput(key + "HeadingErrorDeg", angle);
    Logger.recordOutput(key + "Passed", r.pass());
    Logger.recordOutput(key + "PeakSteerRequestRadPerSec", peakSteerRate);
    Logger.recordOutput(key + "PeakWheelStepMps", peakWheelStep);
    System.out.printf(Locale.ROOT,
        "%s %s %s | tracking RMS %.3f m | estimated RMS %.3f m | peak %.3f m | endpoint %.3f m | yaw %.2f deg | steer %.2f rad/s | wheel step %.3f m/s%n",
        mode,
        path.name(), r.pass() ? "PASS" : "FAIL", r.rms(), r.estimatedRms(), peak, truthError, angle,
        peakSteerRate, peakWheelStep);
    if (++index == paths.size()) finished = true;
    else beginLeg();
  }

  @Override
  public boolean isFinished() {
    return finished;
  }

  @Override
  public void end(boolean interrupted) {
    limiter = null;
    timer.stop();
    drive.stop();
    if (interrupted) Logger.recordOutput(ROOT + "Status", "Interrupted");
    else if (results.size() == ROUTES.size()) {
      double rms = Math.sqrt(trackingSquares / trackingSamples);
      double steering = Math.sqrt(steeringSquares / transitions);
      double wheelStep = Math.sqrt(wheelStepSquares / transitions);
      metrics.finish(rms, steering, wheelStep, results);
      Logger.recordOutput(ROOT + "MotionRmsMeters", rms);
      Logger.recordOutput(ROOT + "SteerRequestRmsRadPerSec", steering);
      Logger.recordOutput(ROOT + "WheelStepRmsMps", wheelStep);
      System.out.printf(Locale.ROOT,
          "%s TOTAL | motion RMS %.5f m | steering RMS %.3f rad/s | wheel step RMS %.5f m/s%n",
          mode, rms, steering, wheelStep);
      Logger.recordOutput(ROOT + "Status", "Complete");
      Logger.recordOutput(ROOT + "Passed", results.stream().allMatch(Result::pass));
    }
  }
}
