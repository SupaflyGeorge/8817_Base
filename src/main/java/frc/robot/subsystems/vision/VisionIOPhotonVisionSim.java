package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Rotation2d;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

/** Each camera shares one scene. These are synthetic settings, not a hardware profile. */
public final class VisionIOPhotonVisionSim extends VisionIOPhotonVision {
  public VisionIOPhotonVisionSim(VisionConstants.Mount mount, VisionSystemSim scene) {
    super(mount.name(), mount.transform());
    var props = new SimCameraProperties();
    props.setCalibration(800, 600, Rotation2d.fromDegrees(90));
    props.setCalibError(0.30, 0.10);
    props.setFPS(20);
    props.setAvgLatencyMs(Double.parseDouble(System.getProperty("bench.latency", "40")));
    if (System.getProperty("bench.seed") != null) {
      props.setRandomSeed(Long.getLong("bench.seed") + mount.name().hashCode());
    }
    props.setLatencyStdDevMs(8);
    var simulated = new PhotonCameraSim(camera, props, VisionConstants.aprilTagLayout);
    simulated.enableRawStream(false);
    simulated.enableProcessedStream(false);
    scene.addCamera(simulated, mount.transform());
  }
}
