package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;

/** Robot-relative display transforms for ascope/Robot_8817. No control or inventory effects. */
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

  void step() {
    // Illustrative rates chosen for readability in the viewer.
    speed += MathUtil.clamp(requestedSpeed - speed, -0.6, 0.6);
    double displayRate = automaticHood >= 0 ? speed * 2.5 : 12;
    if (spinning) drum = Math.IEEEremainder(drum + displayRate * IntakeIOSim.DT, 2 * Math.PI);
    double target = -Math.toRadians(24) * (automaticHood >= 0 ? automaticHood : raised ? 1 : 0);
    hood += MathUtil.clamp(target - hood, -0.025, 0.025);
  }

  private static Pose3d part(double x, double z, double pitch) {
    return new Pose3d(x, 0, z, new Rotation3d(0, pitch, 0));
  }

  Pose3d[] poses(double pivot, double roller) {
    double front = IntakeIOSim.FRONT;
    double x = Math.sin(pivot);
    double z = Math.cos(pivot);
    // The intake pushes the sliding hopper after taking up a little free travel.
    double slide = 0.18 * MathUtil.clamp((x - 0.12) / 0.88, 0, 1);
    return new Pose3d[] {
      part(front, 0.09, pivot),
      part(front + IntakeIOSim.REACH * x, 0.09 + IntakeIOSim.REACH * z, roller),
      part(front + 0.20 * x, 0.09 + 0.20 * z, roller),
      part(slide, 0, 0),
      part(0.258 + slide, 0.344, spinning ? -drum : -roller),
      part(-0.245, 0.445, drum),
      part(-0.245, 0.445, hood)
    };
  }
}
