package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.*;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;

/** Floor interaction and geometric scoring for the 2026 simulation. */
final class FuelField {
  private SimulatedArena arena;
  BooleanSupplier red = () -> false;

  boolean red() {
    return red.getAsBoolean();
  }

  boolean active() {
    return arena != null;
  }

  void load() {
    arena = SimulatedArena.getInstance();
    // In 0.4.0-beta efficiency mode populates only the opposite end's depot.
    // Use the native full layout for field resets, leaving arena preferences intact.
    if (arena instanceof org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt rebuilt) {
      boolean previous = rebuilt.getEfficiencyMode();
      try {
        rebuilt.setEfficiencyMode(false);
        rebuilt.resetFieldForAuto();
      } finally {
        rebuilt.setEfficiencyMode(previous);
      }
    } else {
      arena.resetFieldForAuto();
    }
  }

  void clear() {
    if (active()) arena.clearGamePieces();
    arena = null;
  }

  private static Translation2d inMouth(Pose2d robot, Translation2d piece) {
    var p = piece.minus(robot.getTranslation()).rotateBy(robot.getRotation().unaryMinus());
    return p.getX() >= IntakeIOSim.FRONT && p.getX() <= IntakeIOSim.MOUTH_END
        && Math.abs(p.getY()) <= 0.31 ? p : null;
  }

  Translation2d collect(Pose2d robot, List<Translation2d> practice) {
    if (active()) {
      for (var piece : arena.gamePiecesOnField()) {
        if (!(piece instanceof RebuiltFuelOnField)) continue;
        var local = inMouth(robot, piece.getPoseOnField().getTranslation());
        if (local != null && arena.removeGamePiece(piece)) return local;
      }
    } else {
      for (int n = 0; n < practice.size(); n++) {
        var local = inMouth(robot, practice.get(n));
        if (local != null) {
          practice.remove(n);
          return local;
        }
      }
    }
    return null;
  }

  private static Translation2d bounded(Translation2d p) {
    return new Translation2d(MathUtil.clamp(p.getX(), 0.075, 16.54105 - 0.075),
        MathUtil.clamp(p.getY(), 0.075, 8.06926 - 0.075));
  }

  void drop(Translation2d p, List<Translation2d> practice) {
    if (active()) arena.addGamePiece(new RebuiltFuelOnField(bounded(p)));
    else practice.add(p);
  }

  Pose3d[] poses(List<Translation2d> practice, List<Bounce> bouncing) {
    var output = new ArrayList<Pose3d>();
    if (active()) output.addAll(arena.getGamePiecesPosesByType("Fuel"));
    else for (var p : practice) output.add(new Pose3d(p.getX(), p.getY(), 0.075, new Rotation3d()));
    for (var b : bouncing) output.add(b.pose());
    return output.toArray(Pose3d[]::new);
  }

  // 2026 manual 5.4. Approximate the opening as a level regular hexagon.
  static final double RIM = 72 * 0.0254;
  static final double HALF_WIDTH = 41.7 * 0.0254 / 2;

  static Translation2d center(boolean red) {
    return new Translation2d(red ? 11.938 : 4.5974, 4.034536);
  }

  static boolean inside(double x, double y, boolean red) {
    double dx = Math.abs(x - center(red).getX());
    double dy = Math.abs(y - center(red).getY());
    return Math.max(dx, 0.5 * dx + Math.sqrt(0.75) * dy) < HALF_WIDTH;
  }

  static boolean crossesHub(Pose3d before, Pose3d after, boolean red) {
    if (before.getZ() <= RIM || after.getZ() > RIM) return false;
    double u = (before.getZ() - RIM) / (before.getZ() - after.getZ());
    var p = before.getTranslation().interpolate(after.getTranslation(), u);
    return inside(p.getX(), p.getY(), red);
  }

  /** Simple damped bounce and roll before returning a miss to the ground simulation. */
  static final class Bounce {
    private Translation2d pos;
    private Translation2d velocity;
    private double z = 0.075, vz = 1.1;

    Bounce(Translation2d pos, Rotation2d heading) {
      this.pos = pos;
      velocity = new Translation2d(-1.4, 0).rotateBy(heading);
    }

    Pose3d pose() {
      return new Pose3d(pos.getX(), pos.getY(), z, new Rotation3d());
    }

    boolean step(FuelField field, List<Translation2d> practice) {
      double dt = IntakeIOSim.DT;
      pos = pos.plus(velocity.times(dt));
      if (field.active()) {
        var clamped = bounded(pos);
        velocity = new Translation2d(velocity.getX() * (clamped.getX() == pos.getX() ? 1 : -0.5),
            velocity.getY() * (clamped.getY() == pos.getY() ? 1 : -0.5));
        pos = clamped;
      }
      if (vz != 0 || z > 0.075) {
        vz -= 9.81 * dt;
        z += vz * dt;
        if (z <= 0.075) {
          z = 0.075;
          vz = vz < -0.45 ? -0.42 * vz : 0;
        }
      }
      velocity = velocity.times(0.91);
      if (z > 0.075 || vz != 0 || velocity.getNorm() > 0.08) return false;
      field.drop(pos, practice);
      return true;
    }
  }
}
