package frc.robot.subsystems.intake;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.util.Color8Bit;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;

/** Side elevation in meters, with the chassis origin on the bottom center of the canvas. */
final class IntakeDisplay {
  private static final Color8Bit STEEL = new Color8Bit(98, 126, 156);
  private static final Color8Bit GOLD = new Color8Bit(255, 198, 34);
  private static final Color8Bit CYAN = new Color8Bit(30, 214, 208);
  private static final Color8Bit REVERSE = new Color8Bit(255, 127, 59);
  private static final Color8Bit RED = new Color8Bit(255, 55, 76);
  private static final Color8Bit EMPTY = new Color8Bit(53, 71, 96);
  private static final Pose3d TIP = RobotVisual.outerRoller(0, 0);
  private static final double DX = TIP.getX() - RobotVisual.PIVOT_X;
  private static final double DZ = TIP.getZ() - RobotVisual.PIVOT_Z;
  private static final double STOWED_DEG = Math.toDegrees(Math.atan2(DZ, DX));
  private static final double CENTER = 0.85;
  final LoggedMechanism2d view = new LoggedMechanism2d(2 * CENTER, 0.80, new Color8Bit(12, 21, 36));
  final LoggedMechanismLigament2d arm;
  final LoggedMechanismLigament2d spoke;
  private final LoggedMechanismLigament2d[] slots = new LoggedMechanismLigament2d[IntakeIOSim.CAPACITY];
  private final LoggedMechanismLigament2d status;

  IntakeDisplay() {
    double front = IntakeIOSim.FRONT;
    view.getRoot("Chassis", CENTER - front, 0.09)
        .append(new LoggedMechanismLigament2d("Frame", front * 2, 0, 12, STEEL));
    var pivot = view.getRoot("Pivot", CENTER + RobotVisual.PIVOT_X, RobotVisual.PIVOT_Z);
    arm = pivot.append(new LoggedMechanismLigament2d("Arm", Math.hypot(DX, DZ), STOWED_DEG, 9, CYAN));
    // A single bright spoke avoids symmetric patterns that look stationary at high speed.
    spoke = arm.append(new LoggedMechanismLigament2d("Roller", 0.068, 0, 8, GOLD));
    arm.append(new LoggedMechanismLigament2d("Hub", 0.012, 180, 12, STEEL));
    for (int n = 0; n < 2; n++) {
      double x = CENTER + (n == 0 ? -0.29 : 0.29);
      view.getRoot("Support" + n, x, 0.09)
          .append(new LoggedMechanismLigament2d("Post", 0.37, 90, 5, STEEL));
    }
    view.getRoot("Hopper", CENTER - 0.29, 0.33)
        .append(new LoggedMechanismLigament2d("Floor", 0.58, 0, 5, STEEL));
    for (int n = 0; n < slots.length; n++) {
      slots[n] = view.getRoot("Slot" + n, CENTER + 0.243 - (n % 10) * 0.054, 0.35 + (n / 10) * 0.032)
          .append(new LoggedMechanismLigament2d("Fuel", 0.023, 90, 6, EMPTY));
    }
    status = view.getRoot("State", CENTER - 0.29, 0.52)
        .append(new LoggedMechanismLigament2d("Indicator", 0.58, 0, 6, STEEL));
  }

  void update(IntakeIO.IntakeIOInputs inputs, double rollerRad) {
    arm.setAngle(STOWED_DEG - Math.toDegrees(RobotVisual.armAngle(inputs.pivotPositionRad)));
    // The spoke inherits arm rotation, so only the local roller spin is added.
    spoke.setAngle(-Math.toDegrees(rollerRad) - STOWED_DEG);
    var color = inputs.jammed ? RED : inputs.full ? GOLD
        : inputs.rollerAppliedVolts < 0 ? REVERSE
        : inputs.rollerAppliedVolts > 0 ? CYAN : STEEL;
    arm.setColor(color);
    status.setColor(color);
    for (int n = 0; n < slots.length; n++) slots[n].setColor(n < inputs.hopperCount ? GOLD : EMPTY);
    Logger.recordOutput("Simulation/IntakeView", view);
  }
}
