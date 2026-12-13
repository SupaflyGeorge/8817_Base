// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.generated.TunerConstants;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController.GenericMotorController;

/** One module on the shared MapleSim chassis. The arena advances all four together. */
public class ModuleIOSim implements ModuleIO {
  private final SwerveModuleSimulation module;
  private final GenericMotorController driveMotor;
  private final GenericMotorController turnMotor;
  private final PIDController turn = new PIDController(8.0, 0, 0.12);
  private final double driveKv =
      TunerConstants.FrontLeft.DriveMotorGearRatio / DCMotor.getKrakenX60Foc(1).KvRadPerSecPerVolt;

  public ModuleIOSim(SwerveModuleSimulation module) {
    this.module = module;
    driveMotor = module.useGenericMotorControllerForDrive().withCurrentLimit(Amps.of(80));
    turnMotor = module.useGenericControllerForSteer().withCurrentLimit(Amps.of(40));
    turn.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    inputs.driveConnected = true;
    inputs.drivePositionRad = module.getDriveWheelFinalPosition().in(Radians);
    inputs.driveVelocityRadPerSec = module.getDriveWheelFinalSpeed().in(RadiansPerSecond);
    inputs.driveAppliedVolts = module.getDriveMotorAppliedVoltage().in(Volts);
    inputs.driveCurrentAmps = Math.abs(module.getDriveMotorStatorCurrent().in(Amps));
    inputs.turnConnected = true;
    inputs.turnEncoderConnected = true;
    inputs.turnAbsolutePosition = module.getSteerAbsoluteFacing();
    inputs.turnPosition = inputs.turnAbsolutePosition;
    inputs.turnVelocityRadPerSec = module.getSteerAbsoluteEncoderSpeed().in(RadiansPerSecond);
    inputs.turnAppliedVolts = module.getSteerMotorAppliedVoltage().in(Volts);
    inputs.turnCurrentAmps = Math.abs(module.getSteerMotorStatorCurrent().in(Amps));
    inputs.odometryTimestamps = new double[] {Timer.getFPGATimestamp()};
    inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
    inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
  }

  @Override
  public void setDriveOpenLoop(double volts) {
    driveMotor.requestVoltage(Volts.of(volts));
  }

  @Override
  public void setTurnOpenLoop(double volts) {
    turn.reset();
    turnMotor.requestVoltage(Volts.of(volts));
  }

  @Override
  public void setDriveVelocity(double target) {
    double error = target - module.getDriveWheelFinalSpeed().in(RadiansPerSecond);
    setDriveOpenLoop(driveKv * target + 0.05 * error);
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    double volts = turn.calculate(module.getSteerAbsoluteFacing().getRadians(), rotation.getRadians());
    turnMotor.requestVoltage(Volts.of(volts));
  }
}
