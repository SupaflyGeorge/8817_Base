package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.*;

/** Visual surface over MapleSim's planar drivetrain. 2026 manual section 5.5. */
public final class BumpSurface {
  private BumpSurface() {}

  public static final double BLUE_X = 4.625594;
  public static final double RED_X = 16.54105 - BLUE_X;
  public static final double Y = 4.03463;
  private static final double HALF_DEPTH = 1.128 / 2;
  private static final double HEIGHT = 0.1654;

  static double height(Translation2d at) {
    double dx = Math.min(Math.abs(at.getX() - BLUE_X), Math.abs(at.getX() - RED_X));
    double dy = Math.abs(at.getY() - Y) - 0.5969;
    if (dy < 0 || dy > 1.854 || dx >= HALF_DEPTH) return 0;
    return HEIGHT * (1 - dx / HALF_DEPTH);
  }

  public static Pose3d pose(Pose2d robot) {
    // Fit the attitude from four wheel contact heights. Lift at the crest for belly clearance.
    double halfX = 0.250825, halfY = 0.314325;
    double sum = 0, longitudinal = 0, lateral = 0;
    for (int x : new int[] {-1, 1}) {
      for (int y : new int[] {-1, 1}) {
        var wheel = new Translation2d(x * halfX, y * halfY).rotateBy(robot.getRotation());
        double h = height(robot.getTranslation().plus(wheel));
        sum += h;
        longitudinal += x * h;
        lateral += y * h;
      }
    }
    double z = Math.max(height(robot.getTranslation()), sum / 4);
    return new Pose3d(robot.getX(), robot.getY(), z,
        new Rotation3d(Math.atan(lateral / (4 * halfY)), -Math.atan(longitudinal / (4 * halfX)),
            robot.getRotation().getRadians()));
  }
}
