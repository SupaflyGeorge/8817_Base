package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;

/** Robot-relative display transforms for ascope/Robot_8817. CAD poses shared with the simulated intake mouth. */
final class RobotVisual {
  private boolean spinning, raised;
  private double drum, hood, speed, requestedSpeed;
  private double automaticHood = -1;

  void track(HubAssist plan) {
    automaticHood = plan.hoodFraction();
    requestedSpeed = plan.speedMps();
    spinning = true;
  }

  double speed() { return speed; }

  void preview(boolean spin, boolean raiseHood) {
    automaticHood = -1;
    requestedSpeed = 0;
    spinning = spin;
    raised = raiseHood;
  }

  void reset() {
    preview(false, false);
    drum = hood = speed = 0;
  }

  double hoodFraction() {
    return -hood / Math.toRadians(24);
  }

  void step() { step(1); }

  void step(double drumFraction) {
    // Illustrative rates chosen for readability in the viewer.
    speed += MathUtil.clamp(requestedSpeed * drumFraction - speed, -0.6, 0.6);
    double displayRate = automaticHood >= 0 ? speed * 2.5 : 12 * drumFraction;
    if (spinning) drum = Math.IEEEremainder(drum + displayRate * IntakeIOSim.DT, 2 * Math.PI);
    double target = -Math.toRadians(24) * (automaticHood >= 0 ? automaticHood : raised ? 1 : 0);
    hood += MathUtil.clamp(target - hood, -0.025, 0.025);
  }

  private static Pose3d part(double x, double z, double pitch) {
    return new Pose3d(x, 0, z, new Rotation3d(0, pitch, 0));
  }

  // STEP coordinates in meters from the center of the chassis at carpet height.
  static final double PIVOT_X = 0.2794;
  static final double PIVOT_Z = 0.21209;

  private static Pose3d rollerPose(double x, double z, double angle, double spin) {
    double dx = x - PIVOT_X;
    double dz = z - PIVOT_Z;
    return part(
        PIVOT_X + Math.cos(angle) * dx + Math.sin(angle) * dz,
        PIVOT_Z - Math.sin(angle) * dx + Math.cos(angle) * dz,
        angle + spin);
  }

  static double armAngle(double pivot) {
    return Math.toRadians(156) * MathUtil.clamp(pivot / (Math.PI / 2), 0, 1);
  }

  static Pose3d outerRoller(double pivot, double spin) {
    return rollerPose(0.09226153, 0.45755334, armAngle(pivot), spin);
  }

  Pose3d[] poses(double pivot, double roller) {
    // The simple sim sweeps 90 degrees. The folded CAD arm has a longer visual sweep.
    double arm = armAngle(pivot);
    double slide = 0.18 * MathUtil.clamp((Math.sin(pivot) - 0.12) / 0.88, 0, 1);
    return new Pose3d[] {
      part(PIVOT_X, PIVOT_Z, arm),
      outerRoller(pivot, roller),
      rollerPose(0.07979372, 0.35833381, arm, roller),
      part(slide, 0, 0),
      part(-0.008636, 0.3422015, spinning ? -drum : -roller),
      part(-0.2413, 0.4438015, drum),
      part(-0.2413, 0.4438015, hood)
    };
  }
}
