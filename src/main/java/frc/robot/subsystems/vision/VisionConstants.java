package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

/** Provisional mounts in meters. Replace with measured extrinsics before enabling REAL. */
public final class VisionConstants {
  private VisionConstants() {}

  public static final AprilTagFieldLayout aprilTagLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
  public static final int REAL_CAMERAS = 0;
  public static final int SIM_CAMERAS = 2;

  public record Mount(String name, Transform3d transform) {}

  static final Mount[] mounts = {
    mount("front_left", 0.25, 0.31, 35),
    mount("rear_right", -0.25, -0.31, -145),
    mount("front_right", 0.25, -0.31, -35),
    mount("rear_left", -0.25, 0.31, 145)
  };

  private static Mount mount(String name, double x, double y, double yaw) {
    return new Mount(name, new Transform3d(x, y, 0.50,
        new Rotation3d(0, Math.toRadians(-20), Math.toRadians(yaw))));
  }
}
