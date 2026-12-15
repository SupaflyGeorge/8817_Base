package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.drive.BumpSurface;

/** SIM practice only. The game arc is parameterized in field units, not physical motor RPM. */
public record HubAssist(double distance, double errorRad, double hoodFraction,
    double speedMps, boolean valid, boolean ready) {
  static double travelTime(double hood) {
    return 0.69 + 0.18 * hood;
  }
  static final double REAR_OFFSET = 0.245;

  public static HubAssist solve(Pose2d estimate, ChassisSpeeds measured, boolean red, boolean fresh) {
    var velocity = new Translation2d(measured.vxMetersPerSecond, measured.vyMetersPerSecond)
        .rotateBy(estimate.getRotation());
    var delta = FuelField.center(red).minus(estimate.getTranslation());
    var adjusted = delta;
    for (int n = 0; n < 4; n++) {
      double tilt = MathUtil.clamp((6.5 - adjusted.getNorm()) / 5, 0, 1);
      adjusted = delta.minus(velocity.times(travelTime(tilt)));
    }
    double error = adjusted.getAngle().plus(Rotation2d.kPi).minus(estimate.getRotation()).getRadians();
    double range = adjusted.getNorm();
    double hood = MathUtil.clamp((6.5 - range) / 5, 0, 1);
    double speed = Math.max(0, range - REAR_OFFSET) / travelTime(hood);
    boolean valid = fresh && range >= 1.35 && range <= 6.5
        && delta.getNorm() >= 1.25 && BumpSurface.pose(estimate).getZ() < 0.001
        && velocity.getNorm() <= 2.5;
    boolean ready = valid && velocity.getNorm() <= .08 && Math.abs(error) < Math.toRadians(1.8)
        && Math.abs(measured.omegaRadiansPerSecond) <= .12;
    return new HubAssist(delta.getNorm(), error, hood, speed, valid, ready);
  }

  public double turnRate() {
    return valid ? MathUtil.clamp(5 * errorRad, -3.5, 3.5) : 0;
  }
}
