package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/** Robot-side contract. Angles measure deployment from the stowed position. */
public interface IntakeIO {
  @AutoLog
  class IntakeIOInputs {
    public double pivotPositionRad;
    public double pivotVelocityRadPerSec;
    public double rollerVelocityRadPerSec;
    public double rollerAppliedVolts;
    public double rollerCurrentAmps;
    public int inactive;
    public int shots;
    public int scored;
    public int missed;
    public double accuracyPercent;
    public boolean fieldMode;
    public int hopperCount;
    public boolean jammed;
    public boolean full;
  }

  default void updateInputs(IntakeIOInputs inputs) {}
  default void setDeployed(boolean deployed) {}
  default void setRollerVolts(double volts) {}
}
