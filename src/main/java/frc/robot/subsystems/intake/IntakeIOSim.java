package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.*;
import frc.robot.subsystems.drive.RobotPhysics;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/** Isolated practice pieces. All dimensions and response times are provisional SIM estimates. */
public final class IntakeIOSim implements IntakeIO {
  static final int CAPACITY = 6;
  private static final double DT = 0.020;
  private static final double FRONT = RobotPhysics.LENGTH_X_METERS / 2;
  private static final double REACH = 0.32;
  private final Supplier<Pose2d> pose;
  private final List<Translation2d> pieces = new ArrayList<>();
  private int held;
  private boolean deployed, jammed;
  private double angle, speed, volts, reverseTime, cooldown;

  public IntakeIOSim(Supplier<Pose2d> pose) {
    this.pose = pose;
    stage(pose.get());
  }

  public void stage(Pose2d start) {
    var staged = new ArrayList<Translation2d>();
    for (double y : new double[] {0, -0.20, 0.20}) {
      staged.add(start.getTranslation().plus(new Translation2d(1.75, y).rotateBy(start.getRotation())));
    }
    reset(staged);
  }

  void reset(List<Translation2d> staged) {
    pieces.clear();
    pieces.addAll(staged);
    held = 0;
    jammed = deployed = false;
    angle = speed = volts = reverseTime = cooldown = 0;
  }

  public void injectJam() {
    jammed = true;
    reverseTime = 0;
  }

  @Override
  public void setDeployed(boolean deployed) {
    this.deployed = deployed;
  }

  @Override
  public void setRollerVolts(double volts) {
    this.volts = MathUtil.clamp(volts, -12, 12);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    var robot = pose.get();
    double delta = MathUtil.clamp((deployed ? Math.PI / 2 : 0) - angle, -6 * DT, 6 * DT);
    angle += delta;
    boolean ready = angle >= Math.toRadians(85);
    double applied = ready && !(held == CAPACITY && volts > 0) ? volts : 0;
    cooldown = Math.max(0, cooldown - DT);
    reverseTime = applied < -2 ? reverseTime + DT : 0;
    if (jammed && reverseTime >= 0.20 - 1e-9) {
      jammed = false;
      cooldown = 0.16;
    }
    double target = jammed ? 0 : applied * 12;
    speed += (target - speed) * (1 - Math.exp(-DT / 0.06));
    if (!jammed && cooldown <= 0) {
      if (applied > 0 && speed > 45 && held < CAPACITY) {
        for (int n = 0; n < pieces.size(); n++) {
          var local = pieces.get(n).minus(robot.getTranslation()).rotateBy(robot.getRotation().unaryMinus());
          if (local.getX() >= FRONT && local.getX() <= FRONT + REACH
              && Math.abs(local.getY()) <= 0.31) {
            pieces.remove(n);
            held++;
            cooldown = 0.10;
            break;
          }
        }
      } else if (applied < 0 && speed < -40 && held > 0) {
        held--;
        var offset = new Translation2d(FRONT + REACH + 0.20, (held % 3 - 1) * 0.20);
        pieces.add(robot.getTranslation().plus(offset.rotateBy(robot.getRotation())));
        cooldown = 0.16;
      }
    }
    inputs.pivotPositionRad = angle;
    inputs.pivotVelocityRadPerSec = delta / DT;
    inputs.rollerVelocityRadPerSec = speed;
    inputs.rollerAppliedVolts = applied;
    inputs.rollerCurrentAmps = Math.min(40, Math.abs(applied - speed / 12) * 4 + Math.abs(speed) * 0.03);
    inputs.hopperCount = held;
    inputs.full = held == CAPACITY;
    inputs.jammed = jammed;
  }

  public Pose3d[] fieldPieces() {
    return pieces.stream().map(p -> new Pose3d(p.getX(), p.getY(), 0.075, new Rotation3d()))
        .toArray(Pose3d[]::new);
  }

  public Pose3d rollerPose() {
    return new Pose3d(pose.get()).transformBy(new Transform3d(
        FRONT + REACH * Math.sin(angle), 0, 0.09 + REACH * Math.cos(angle), new Rotation3d()));
  }
}
