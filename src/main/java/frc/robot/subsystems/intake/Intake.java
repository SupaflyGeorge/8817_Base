package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public final class Intake extends SubsystemBase {
  public enum Mode { STOW, COLLECT, REVERSE }

  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private final IntakeDisplay display;
  private Mode mode = Mode.STOW;

  public Intake(IntakeIO io) {
    this.io = io;
    display = io instanceof IntakeIOSim ? new IntakeDisplay() : null;
  }

  public void set(Mode mode) {
    this.mode = mode;
    io.setDeployed(mode != Mode.STOW);
    io.setRollerVolts(switch (mode) {
      case COLLECT -> 9;
      case REVERSE -> -7;
      case STOW -> 0;
    });
  }

  public int count() {
    return inputs.hopperCount;
  }

  @Override
  public void periodic() {
    if (DriverStation.isDisabled()) {
      set(Mode.STOW);
      if (io instanceof IntakeIOSim sim) sim.setScoring(false, false);
    }
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);
    Logger.recordOutput("Intake/Mode", mode.name());
    if (io instanceof IntakeIOSim sim) {
      Logger.recordOutput("Simulation/AirborneFuel", sim.airborne());
      Logger.recordOutput("Simulation/RobotComponents", sim.components());
      display.update(inputs, sim.rollerRad());
      Logger.recordOutput("Simulation/HopperPieces", sim.hopperPieces());
      Logger.recordOutput("Simulation/PracticePieces", sim.fieldPieces());
      Logger.recordOutput("Simulation/IntakeRoller", sim.rollerPose());
    }
  }
}
