package frc.robot.commands;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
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

  record Result(String name, double rms, double estimatedRms, double peak,
      double endpoint, double headingDeg) {
    boolean pass() {
      return endpoint < 0.05 && headingDeg < 2;
    }
  }

  public ChoreoBenchmark(Drive drive, MapleDriveSim sim) {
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

  @Override
  public void initialize() {
    drive.stop();
    results.clear();
    finished = false;
    index = 0;
    Logger.recordOutput(ROOT + "Passed", false);
    try {
      paths = loadPaths();
      var start = paths.get(0).getInitialPose(false).orElseThrow();
      if (!near(start, drive.getPose(), 0.25, 10)) {
        throw new IllegalStateException("Restart simulation at (2, 4, 0 deg) before running");
      }
      beginLeg();
    } catch (RuntimeException ex) {
      finished = true;
      Logger.recordOutput(ROOT + "Status", "Aborted: " + ex.getMessage());
      System.err.println("Choreo benchmark aborted: " + ex.getMessage());
    }
  }

  private void beginLeg() {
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
    double duration = path.getTotalTime();
    var ref = path.sampleAt(Math.min(t, duration), false).orElseThrow();
    var target = ref.getPose();
    Pose2d actual = sim.pose();
    Pose2d estimated = drive.getPose();
    double truthError = distance(target, actual);
    double estimatedError = distance(target, estimated);
    Logger.recordOutput("Odometry/TrajectorySetpoint", target);
    Logger.recordOutput(ROOT + "TruthErrorMeters", truthError);
    Logger.recordOutput(ROOT + "EstimatedErrorMeters", estimatedError);
    drive.runVelocity(follow(estimated, ref));
    if (t <= duration) {
      samples++;
      truthSquares += truthError * truthError;
      estimatedSquares += estimatedError * estimatedError;
      peak = Math.max(peak, truthError);
    }
    if (t < duration + SETTLE_SECONDS) return;
    double angle = Math.abs(target.getRotation().minus(actual.getRotation()).getDegrees());
    var r = new Result(path.name(), Math.sqrt(truthSquares / samples),
        Math.sqrt(estimatedSquares / samples), peak, truthError, angle);
    results.add(r);
    String key = ROOT + path.name() + "/";
    Logger.recordOutput(key + "RmsMeters", r.rms());
    Logger.recordOutput(key + "EstimatedRmsMeters", r.estimatedRms());
    Logger.recordOutput(key + "PeakMeters", peak);
    Logger.recordOutput(key + "EndpointMeters", truthError);
    Logger.recordOutput(key + "HeadingErrorDeg", angle);
    Logger.recordOutput(key + "Passed", r.pass());
    System.out.printf(Locale.ROOT,
        "%s %s | tracking RMS %.3f m | estimated RMS %.3f m | peak %.3f m | endpoint %.3f m | yaw %.2f deg%n",
        path.name(), r.pass() ? "PASS" : "FAIL", r.rms(), r.estimatedRms(), peak, truthError, angle);
    if (++index == paths.size()) finished = true;
    else beginLeg();
  }

  @Override
  public boolean isFinished() {
    return finished;
  }

  @Override
  public void end(boolean interrupted) {
    timer.stop();
    drive.stop();
    if (interrupted) Logger.recordOutput(ROOT + "Status", "Interrupted");
    else if (results.size() == ROUTES.size()) {
      Logger.recordOutput(ROOT + "Status", "Complete");
      Logger.recordOutput(ROOT + "Passed", results.stream().allMatch(Result::pass));
    }
  }
}
