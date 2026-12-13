package frc.robot.subsystems.vision;

import frc.robot.subsystems.vision.VisionIO.PoseObservation;

final class VisionFilter {
  private VisionFilter() {}

  static boolean accept(PoseObservation o, double now) {
    var p = o.pose();
    var layout = VisionConstants.aprilTagLayout;
    return o.tagCount() > 0
        && o.timestamp() <= now && o.timestamp() >= now - 0.5
        && o.averageTagDistance() > 0 && o.averageTagDistance() <= (o.tagCount() == 1 ? 4 : 7)
        && (o.tagCount() > 1 || (o.ambiguity() >= 0 && o.ambiguity() <= 0.2))
        && p.getX() >= 0 && p.getX() <= layout.getFieldLength()
        && p.getY() >= 0 && p.getY() <= layout.getFieldWidth()
        && Math.abs(p.getZ()) <= 0.3
        && Double.isFinite(p.getRotation().getZ());
  }

  static double scale(PoseObservation o) {
    return Math.max(1, o.averageTagDistance() * o.averageTagDistance() / o.tagCount());
  }
}
