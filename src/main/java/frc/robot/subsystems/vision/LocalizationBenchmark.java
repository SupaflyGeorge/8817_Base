package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.*;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.*;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Locale;
import org.littletonrobotics.junction.Logger;
import org.photonvision.simulation.VisionSystemSim;

/** SIM only. Three shadow estimators, one motion sequence, identical shared observations. */
public final class LocalizationBenchmark extends Command {
  static final int DRIVE_TICKS = 450;
  private static final int START = 50, STOP = START + DRIVE_TICKS, INJECT = STOP + 50;
  private static final int END = INJECT + 150;
  private static final String ROOT = "Benchmark/";
  private final Drive drive;
  private final MapleDriveSim sim;
  private final Vision vision;
  private final GyroIO.GyroIOInputs gyro = new GyroIO.GyroIOInputs();
  private final ModuleIO.ModuleIOInputs[] sensors = new ModuleIO.ModuleIOInputs[4];
  private final Trial[] trials = new Trial[3];
  private final VisionIO[] extras = new VisionIO[4];
  private final VisionIO.VisionIOInputs[] frames = new VisionIO.VisionIOInputs[4];
  private VisionSystemSim scene;
  private int tick;
  private double cutoff;

  private record Frame(int camera, PoseObservation observation) {}

  private static final class Trial {
    final SwerveDrivePoseEstimator estimator;
    final LocalizationScore score = new LocalizationScore();
    final int[] used = new int[4];
    final double[] previous = new double[4];
    double last = Double.NEGATIVE_INFINITY;

    Trial(SwerveDrivePoseEstimator estimator) {
      this.estimator = estimator;
    }

    void fuse(Frame frame) {
      var o = frame.observation();
      int camera = frame.camera();
      if (o.timestamp() < last || o.timestamp() <= previous[camera]) return;
      var deviations = Vision.deviations(o);
      estimator.addVisionMeasurement(o.pose().toPose2d(), o.timestamp(), deviations);
      last = previous[camera] = o.timestamp();
      used[camera]++;
    }
  }

  public LocalizationBenchmark(Drive drive, MapleDriveSim sim, Vision vision) {
    this.drive = drive;
    this.sim = sim;
    this.vision = vision;
    addRequirements(drive);
    for (int i = 0; i < 4; i++) sensors[i] = new ModuleIO.ModuleIOInputs();
  }

  private void readSensors() {
    sim.updateInputs(gyro);
    for (int i = 0; i < 4; i++) sim.module(i).updateInputs(sensors[i]);
  }

  private SwerveModulePosition[] positions(int sample) {
    var result = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      var s = sensors[i];
      double radians = sample < 0 ? s.drivePositionRad : s.odometryDrivePositionsRad[sample];
      result[i] = new SwerveModulePosition(radians * TunerConstants.FrontLeft.WheelRadius,
          sample < 0 ? s.turnPosition : s.odometryTurnPositions[sample]);
    }
    return result;
  }

  @Override
  public void initialize() {
    tick = 0;
    drive.stop();
    if (scene == null && SIM_CAMERAS < 4) {
      scene = new VisionSystemSim("benchmark8817");
      scene.addAprilTags(aprilTagLayout);
      for (int i = SIM_CAMERAS; i < 4; i++) {
        extras[i] = new VisionIOPhotonVisionSim(mounts[i], scene);
        frames[i] = new VisionIO.VisionIOInputs();
      }
    }
    cutoff = Timer.getFPGATimestamp();
    readSensors();
    for (int i = 0; i < 3; i++) {
      trials[i] = new Trial(new SwerveDrivePoseEstimator(
          new SwerveDriveKinematics(Drive.getModuleTranslations()), gyro.yawPosition,
          positions(-1), sim.pose()));
    }
    Logger.recordOutput(ROOT + "Status", "Running");
    Logger.recordOutput(ROOT + "StartPose", sim.pose());
  }

  // Reversing translation, strafe and simultaneous translation/rotation. No pose feedback.
  static ChassisSpeeds request(int tick) {
    if (tick < START || tick >= STOP) return new ChassisSpeeds();
    int n = tick - START;
    double sign = n % 100 < 50 ? 1 : -1;
    if (n < 100) return new ChassisSpeeds(1.4 * sign, 0, 0);
    if (n < 200) return new ChassisSpeeds(0, 1.6 * sign, 0);
    if (n < 400) return new ChassisSpeeds(1.2 * sign, 0.6 * sign, 2.5 * sign);
    return new ChassisSpeeds(0, 0, -2.0);
  }

  @Override
  public void execute() {
    readSensors();
    if (tick > 0) {
      for (int j = 0; j < gyro.odometryYawPositions.length; j++) {
        var wheels = positions(j);
        for (var trial : trials) {
          trial.estimator.updateWithTime(gyro.odometryYawTimestamps[j], gyro.odometryYawPositions[j], wheels);
        }
      }
    }
    var truth = sim.pose();
    if (scene != null) scene.update(truth);
    double now = Timer.getFPGATimestamp();
    if (tick == INJECT) {
      cutoff = now;
      var displaced = new Pose2d(truth.getX() + 0.75, truth.getY(), truth.getRotation());
      for (var trial : trials) trial.estimator.resetPosition(gyro.yawPosition, positions(-1), displaced);
    }
    var batch = new ArrayList<Frame>();
    for (int i = 0; i < 4; i++) {
      if (extras[i] != null) extras[i].updateInputs(frames[i]);
      else frames[i] = vision.latest(i);
      for (var o : frames[i].poseObservations) {
        if (o.timestamp() > cutoff && VisionFilter.accept(o, now)) batch.add(new Frame(i, o));
      }
    }
    batch.sort(Comparator.comparingDouble(f -> f.observation().timestamp()));
    for (int i = 0; i < trials.length; i++) {
      var trial = trials[i];
      for (var frame : batch) if (frame.camera() < i + 2) trial.fuse(frame);
      var pose = trial.estimator.getEstimatedPosition();
      double error = truth.getTranslation().getDistance(pose.getTranslation());
      String key = ROOT + (i + 2) + "Cam/";
      Logger.recordOutput(key + "Pose", pose);
      Logger.recordOutput(key + "ErrorMeters", error);
      if (tick > START && tick <= STOP) {
        trial.score.moving(pose, truth, now - trial.last <= 0.15);
      }
      if (tick >= INJECT) trial.score.recovery(tick - INJECT, error);
    }
    Logger.recordOutput(ROOT + "Phase", tick < START ? "Warmup" : tick < STOP ? "Motion"
        : tick < INJECT ? "Settle" : "Recovery");
    drive.runVelocity(request(tick++));
  }

  LocalizationScore.Result result(int cameraCount) {
    return trials[cameraCount - 2].score.result();
  }

  @Override
  public boolean isFinished() {
    return tick >= END;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    if (interrupted) {
      Logger.recordOutput(ROOT + "Status", "Interrupted");
      return;
    }
    for (int i = 0; i < trials.length; i++) {
      String key = ROOT + (i + 2) + "Cam/";
      var r = trials[i].score.result();
      Logger.recordOutput(key + "RmsMeters", r.rms());
      Logger.recordOutput(key + "P95Meters", r.p95());
      Logger.recordOutput(key + "MaxMeters", r.max());
      Logger.recordOutput(key + "HeadingRmsDeg", r.headingRms());
      Logger.recordOutput(key + "CoveragePercent", r.coverage() * 100);
      Logger.recordOutput(key + "RecoverySeconds", r.recoverySeconds());
      Logger.recordOutput(key + "Pass", r.pass());
      System.out.printf(Locale.ROOT,
          "%d cameras %s | RMS %.3f m | P95 %.3f m | max %.3f m | yaw RMS %.2f deg | coverage %.1f%% | recovery %.2f s | frames %s%n",
          i + 2, r.pass() ? "PASS" : "FAIL", r.rms(), r.p95(), r.max(), r.headingRms(),
          r.coverage() * 100, r.recoverySeconds(), java.util.Arrays.toString(trials[i].used));
      for (int j = 0; j < i + 2; j++) {
        Logger.recordOutput(key + "Frames/" + mounts[j].name(), trials[i].used[j]);
      }
    }
    Logger.recordOutput(ROOT + "Phase", "Done");
    Logger.recordOutput(ROOT + "Status", "Complete");
  }
}
