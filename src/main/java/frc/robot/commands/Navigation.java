package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.pathfinding.Pathfinding;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.RobotPhysics;
import frc.robot.subsystems.drive.SwerveLimiter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/** SIM approach poses. Navigation owns only the drivetrain, never the mechanisms. */
public final class Navigation {
  private Navigation() {}

  public enum Goal {
    TRENCH(3.27, 7.30, 0),
    BUMP(3.21, 5.53, 0),
    DEPOT(1.20, 5.96, 180),
    OUTPOST(1.15, 1.00, 180),
    SCORE(2.30, 5.35, 150),
    TOWER(1.98, 4.04, 180);

    final Pose2d blue;

    Goal(double x, double y, double degrees) {
      blue = new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
    }

    public Pose2d pose(boolean red) {
      return red ? RefinedAuto.flip(blue) : blue;
    }
  }

  private static final PathConstraints LIMITS = new PathConstraints(2.4, 2.2, 3.5, 5.0);
  private static final double CLEARANCE =
      Math.hypot(RobotPhysics.LENGTH_X_METERS, RobotPhysics.WIDTH_Y_METERS) / 2 + .05;
  public static final String OBSTACLES = "Navigation/Obstacles";
  private static final String ROOT = "Navigation/";

  public static boolean manual(double x, double y, double turn, double shoot) {
    return Math.hypot(x, y) > .15 || Math.abs(turn) > .15 || shoot > .5;
  }

  /** For autonomous callers. The alliance is sampled when the command starts. */
  public static Command to(Drive drive, Goal goal) {
    return to(drive, goal, () -> false);
  }

  public static Command to(Drive drive, Goal goal, BooleanSupplier override) {
    return approach(drive, goal.blue, override).withName("Navigate " + goal);
  }

  static Command approach(Drive drive, Pose2d blue, BooleanSupplier override) {
    return Commands.defer(() -> {
      boolean red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
          == DriverStation.Alliance.Red;
      return new Run(drive, red ? RefinedAuto.flip(blue) : blue).command(override);
    }, Set.of(drive));
  }

  private static void status(String value) {
    Logger.recordOutput(ROOT + "Status", value);
    SmartDashboard.putString(ROOT + "Status", value);
  }

  private static final class Run {
    private final Drive drive;
    private final Pose2d target;
    private double[] obstacles;
    private SwerveLimiter limiter;
    private int stable;
    private boolean done, blocked;

    Run(Drive drive, Pose2d target) {
      this.drive = drive;
      this.target = target;
    }

    private double distance() {
      return drive.getPose().getTranslation().getDistance(target.getTranslation());
    }

    private double[] read() {
      return SmartDashboard.getNumberArray(OBSTACLES, new double[0]);
    }

    // Dashboard values are absolute field coordinates: minX,minY,maxX,maxY per box.
    private boolean loadObstacles() {
      obstacles = read();
      if (obstacles.length % 4 != 0 || obstacles.length > 64) return false;
      var boxes = new ArrayList<Pair<Translation2d, Translation2d>>();
      for (int i = 0; i < obstacles.length; i += 4) {
        double x = obstacles[i], y = obstacles[i+1], xx = obstacles[i+2], yy = obstacles[i+3];
        if (!(0 <= x && x <= xx && xx <= 16.55 && 0 <= y && y <= yy && yy <= 8.07)) return false;
        var lo = new Translation2d(x - CLEARANCE, y - CLEARANCE);
        var hi = new Translation2d(xx + CLEARANCE, yy + CLEARANCE);
        if (lo.getX() <= target.getX() && target.getX() <= hi.getX()
            && lo.getY() <= target.getY() && target.getY() <= hi.getY()) return false;
        boxes.add(Pair.of(lo, hi));
      }
      Pathfinding.setDynamicObstacles(boxes, drive.getPose().getTranslation());
      return true;
    }

    private void align() {
      var pose = drive.getPose();
      var error = target.getTranslation().minus(pose.getTranslation());
      double yaw = target.getRotation().minus(pose.getRotation()).getRadians();
      var v = drive.getChassisSpeeds();
      boolean settled = error.getNorm() <= .035 && Math.abs(yaw) <= Math.toRadians(2)
          && Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) < .10
          && Math.abs(v.omegaRadiansPerSecond) < .15;
      stable = settled ? stable + 1 : 0;
      done = stable >= 6;
      var correction = error.times(Math.min(3.5, .85 / Math.max(.001, error.getNorm())));
      drive.runPathVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(
          correction.getX(), correction.getY(), MathUtil.clamp(4 * yaw, -2, 2), pose.getRotation()), limiter);
    }

    private Command attempt() {
      if (blocked || done) return Commands.none();
      drive.stop();
      stable = 0;
      if (!loadObstacles()) {
        blocked = true;
        return Commands.none();
      }
      status("Planning");
      return AutoBuilder.pathfindToPose(target, LIMITS)
          .andThen(() -> {
            drive.stop();
            // Never bypass a failed pathfinder with a long straight-line correction.
            blocked = distance() > .55;
            if (!blocked) {
              limiter = drive.newSimLimiter(true);
              status("Aligning");
            }
          })
          .andThen(Commands.run(this::align, drive).until(() -> done).unless(() -> blocked))
          .until(() -> !Arrays.equals(obstacles, read()));
    }

    private Pose2d corner(double x, double y) {
      return target.transformBy(new edu.wpi.first.math.geometry.Transform2d(x, y, Rotation2d.kZero));
    }

    Command command(BooleanSupplier override) {
      Logger.recordOutput(ROOT + "Target", new Pose2d[] {target});
      double x = RobotPhysics.LENGTH_X_METERS / 2, y = RobotPhysics.WIDTH_Y_METERS / 2;
      Logger.recordOutput(ROOT + "Outline", new Pose2d[] {
        corner(x, y), corner(-x, y), corner(-x, -y), corner(x, -y), corner(x, y),
        corner(x, 0), corner(x + .22, 0)
      });
      return Commands.defer(this::attempt, Set.of(drive)).repeatedly()
          .until(() -> done || blocked || override.getAsBoolean())
          .withTimeout(12)
          .finallyDo(interrupted -> {
            drive.stop();
            Pathfinding.setDynamicObstacles(List.of(), drive.getPose().getTranslation());
            Logger.recordOutput(ROOT + "Target", new Pose2d[0]);
            Logger.recordOutput(ROOT + "Outline", new Pose2d[0]);
            Logger.recordOutput(ROOT + "FinalErrorMeters", distance());
            Logger.recordOutput("Odometry/Trajectory", new Pose2d[0]);
            status(interrupted || override.getAsBoolean() ? "Cancelled"
                : blocked ? "Blocked" : done ? "Arrived" : "Timeout");
          });
    }
  }
}
