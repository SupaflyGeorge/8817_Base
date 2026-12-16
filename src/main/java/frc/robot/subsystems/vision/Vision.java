package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.MapleDriveSim;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import java.util.ArrayList;
import java.util.Comparator;
import org.littletonrobotics.junction.Logger;
import org.photonvision.simulation.VisionSystemSim;

/** Register after Drive so the estimator has current odometry before delayed camera updates. */
public final class Vision extends SubsystemBase {
  private final Drive drive;
  private final MapleDriveSim sim;
  private final VisionSystemSim scene;
  private final VisionIO[] cameras;
  private final VisionIOInputsAutoLogged[] inputs;
  private final double[] lastFrame;
  private boolean simDropout;
  public void simulateDropout(boolean drop) {
    simDropout = sim != null && drop;
  }
  private double lastFused = Double.NEGATIVE_INFINITY;

  public Vision(Drive drive, MapleDriveSim sim) {
    this.drive = drive;
    this.sim = sim;
    int count = Constants.currentMode == Constants.Mode.REAL ? REAL_CAMERAS : SIM_CAMERAS;
    if (count < 0 || count > mounts.length) throw new IllegalArgumentException("Expected 0-4 cameras");
    scene = sim != null && count > 0 ? new VisionSystemSim("8817") : null;
    if (scene != null) scene.addAprilTags(aprilTagLayout);
    cameras = new VisionIO[count];
    inputs = new VisionIOInputsAutoLogged[count];
    lastFrame = new double[count];
    for (int i = 0; i < count; i++) {
      var mount = mounts[i];
      inputs[i] = new VisionIOInputsAutoLogged();
      cameras[i] = switch (Constants.currentMode) {
        case SIM -> new VisionIOPhotonVisionSim(mount, scene);
        case REAL -> new VisionIOPhotonVision(mount.name(), mount.transform());
        case REPLAY -> new VisionIO() {};
      };
    }
  }

  VisionIO.VisionIOInputs latest(int camera) {
    return inputs[camera];
  }

  static Matrix<N3, N1> deviations(PoseObservation o) {
    double scale = VisionFilter.scale(o);
    double xy = 0.03 * scale;
    return VecBuilder.fill(xy, xy, o.tagCount() > 1 ? 0.06 * scale : 1e6);
  }

  public int cameraCount() { return inputs.length; }
  public boolean connected(int i) { return inputs[i].connected; }
  public int visibleTags(int i) { return inputs[i].tagIds.length; }
  public double ageMs() {
    return lastFused > drive.lastPoseResetSeconds() ? Logger.getTimestamp() / 1000.0 - lastFused * 1000 : -1;
  }

  public boolean hasRecentPose() {
    double age = Logger.getTimestamp() / 1e6 - lastFused;
    return lastFused > drive.lastPoseResetSeconds() && age >= 0 && age <= 0.50;
  }

  @Override
  public void periodic() {
    if (scene != null) scene.update(sim.pose3d());
    double now = Logger.getTimestamp() / 1e6;
    var batch = new ArrayList<PoseObservation>();
    for (int i = 0; i < cameras.length; i++) {
      String key = "Vision/" + mounts[i].name();
      var in = inputs[i];
      cameras[i].updateInputs(in);
      Logger.processInputs(key, in);
      var accepted = new ArrayList<Pose2d>();
      var rejected = new ArrayList<Pose2d>();
      for (var o : in.poseObservations) {
        if (!simDropout && o.timestamp() > lastFrame[i] && o.timestamp() >= lastFused
            && o.timestamp() > drive.lastPoseResetSeconds() && VisionFilter.accept(o, now)) {
          lastFrame[i] = o.timestamp();
          batch.add(o);
          accepted.add(o.pose().toPose2d());
        } else {
          rejected.add(o.pose().toPose2d());
        }
      }
      Logger.recordOutput(key + "/Accepted", accepted.toArray(Pose2d[]::new));
      Logger.recordOutput(key + "/Rejected", rejected.toArray(Pose2d[]::new));
    }
    batch.sort(Comparator.comparingDouble(PoseObservation::timestamp));
    for (var o : batch) {
      drive.addVisionMeasurement(o.pose().toPose2d(), o.timestamp(), deviations(o));
      lastFused = o.timestamp();
    }
    Logger.recordOutput("Vision/FusedThisLoop", batch.size());
  }
}
