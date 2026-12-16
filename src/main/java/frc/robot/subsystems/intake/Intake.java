package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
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
    if (io instanceof IntakeIOSim sim) sim.connectPower();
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

  public boolean jammed() { return inputs.jammed; }
  public boolean full() { return inputs.full; }
  public Mode mode() { return mode; }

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
      Logger.recordOutput("Power/BusVolts", sim.busVolts());
      Logger.recordOutput("Power/TotalAmps", sim.supplyAmps());
      Logger.recordOutput("Power/MechanismAmps", sim.mechanismAmps());
      Logger.recordOutput("Power/DrumPercent", 100 * sim.drumFraction());
      SmartDashboard.putNumber("Power/TotalAmps", sim.supplyAmps());
      SmartDashboard.putNumber("Power/MechanismAmps", sim.mechanismAmps());
      SmartDashboard.putNumber("Power/DrumPercent", Math.round(100 * sim.drumFraction()));
      SmartDashboard.putNumber("Hub/RollerAmps", inputs.rollerCurrentAmps);
      SmartDashboard.putNumber("Hub/RollerSpeed", inputs.rollerVelocityRadPerSec);
      SmartDashboard.putNumber("Hub/Pivot", Math.toDegrees(inputs.pivotPositionRad));
      SmartDashboard.putNumber("Hub/Accuracy", inputs.accuracyPercent);
      SmartDashboard.putBoolean("Hub/Jammed", inputs.jammed);
      SmartDashboard.putBoolean("Hub/Full", inputs.full);
      SmartDashboard.putString("Hub/Intake", mode.name());
      SmartDashboard.putNumber("Power/BusVolts", sim.busVolts());
      boolean aligned = sim.aligned();
      SmartDashboard.putBoolean("Hub/Ready", sim.ready());
      SmartDashboard.putNumber("Hub/HoodDegrees", sim.hoodDegrees());
      SmartDashboard.putNumber("Hub/SimSpeedMps", sim.simulatedSpeed());
      Logger.recordOutput("Simulation/HubReady", sim.ready());
      Logger.recordOutput("Simulation/HoodDegrees", sim.hoodDegrees());
      Logger.recordOutput("Simulation/SimSpeedMps", sim.simulatedSpeed());
      SmartDashboard.putNumber("Hub/Scored", inputs.scored);
      SmartDashboard.putNumber("Hub/Shots", inputs.shots);
      SmartDashboard.putNumber("Hub/Missed", inputs.missed);
      SmartDashboard.putNumber("Hub/Hopper", inputs.hopperCount);
      SmartDashboard.putBoolean("Hub/Aligned", aligned);
      SmartDashboard.putBoolean("Hub/JustScored", sim.justScored());
      Logger.recordOutput("Simulation/HubAligned", aligned);
      Logger.recordOutput("Simulation/JustScored", sim.justScored());
      Logger.recordOutput("Simulation/LastBatch", sim.lastBatch());
      Logger.recordOutput("Simulation/AirborneFuel", sim.airborne());
      Logger.recordOutput("Simulation/RobotComponents", sim.components());
      display.update(inputs, sim.rollerRad());
      Logger.recordOutput("Simulation/HopperPieces", sim.hopperPieces());
      Logger.recordOutput("Simulation/PracticePieces", sim.fieldPieces());
      Logger.recordOutput("Simulation/IntakeRoller", sim.rollerPose());
    }
  }
}
