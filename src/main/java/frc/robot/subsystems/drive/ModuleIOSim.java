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
import java.util.function.Supplier;
import frc.robot.generated.TunerConstants;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController.GenericMotorController;

/** One module on the shared MapleSim chassis. The arena advances all four together. */
public class ModuleIOSim implements ModuleIO {
  public static final double DRIVE_LIMIT_AMPS = 80.0;
  private final SwerveModuleSimulation module;
  private final GenericMotorController driveMotor;
  private final GenericMotorController turnMotor;
  private final PIDController turn = new PIDController(8.0, 0, 0.12);
  private final double driveKv =
      TunerConstants.FrontLeft.DriveMotorGearRatio / DCMotor.getKrakenX60Foc(1).KvRadPerSecPerVolt;

  private final Supplier<double[]> timestamps;
  private double supplyCap = Double.POSITIVE_INFINITY;
  private double requested, accelerationVolts, velocityVolts, feedbackVolts, targetMps;

  void setCycleLimit(boolean active) {
    driveMotor.withCurrentLimit(Amps.of(active ? 42 : DRIVE_LIMIT_AMPS));
  }

  void setSupplyCap(double cap) { supplyCap = cap; }

  double[] telemetry() {
    double supply = Math.min(supplyCap, edu.wpi.first.wpilibj.RobotController.getBatteryVoltage());
    return new double[] {targetMps, velocityVolts, feedbackVolts, accelerationVolts, requested,
        module.getDriveMotorAppliedVoltage().in(Volts), module.getDriveMotorStatorCurrent().in(Amps),
        Math.abs(requested) >= supply ? 1 : 0,
        module.getDriveWheelFinalSpeed().in(RadiansPerSecond) * TunerConstants.FrontLeft.WheelRadius,
        Math.abs(module.getSteerAbsoluteEncoderSpeed().in(RadiansPerSecond))};
  }

  public ModuleIOSim(SwerveModuleSimulation module, Supplier<double[]> timestamps) {
    this.timestamps = timestamps;
    this.module = module;
    driveMotor = module.useGenericMotorControllerForDrive().withCurrentLimit(Amps.of(DRIVE_LIMIT_AMPS));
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
    inputs.odometryTimestamps = timestamps.get().clone();
    int count = inputs.odometryTimestamps.length;
    inputs.odometryDrivePositionsRad = new double[count];
    inputs.odometryTurnPositions = new Rotation2d[count];
    var wheel = module.getCachedDriveWheelFinalPositions();
    var steer = module.getCachedSteerAbsolutePositions();
    for (int i = 0; i < count; i++) {
      int j = MapleDriveSim.index(i);
      inputs.odometryDrivePositionsRad[i] = wheel[j].in(Radians);
      inputs.odometryTurnPositions[i] = steer[j];
    }
  }

  @Override
  public void setDriveOpenLoop(double volts) {
    requested = volts;
    driveMotor.requestVoltage(Volts.of(edu.wpi.first.math.MathUtil.clamp(volts, -supplyCap, supplyCap)));
  }

  @Override
  public void setTurnOpenLoop(double volts) {
    turn.reset();
    turnMotor.requestVoltage(Volts.of(edu.wpi.first.math.MathUtil.clamp(volts, -supplyCap, supplyCap)));
  }

  @Override
  public void setDriveVelocity(double target) {
    setDriveVelocity(target, 0);
  }

  @Override
  public void setDriveVelocity(double target, double extraVolts) {
    double error = target - module.getDriveWheelFinalSpeed().in(RadiansPerSecond);
    targetMps = target * TunerConstants.FrontLeft.WheelRadius;
    velocityVolts = driveKv * target;
    feedbackVolts = 0.05 * error;
    accelerationVolts = extraVolts;
    // MapleSim enforces current limits and sag. Limit extra output at the available rail too.
    requested = velocityVolts + feedbackVolts + extraVolts;
    double rail = Math.min(supplyCap, edu.wpi.first.wpilibj.RobotController.getBatteryVoltage());
    double cap = extraVolts == 0 ? supplyCap : rail;
    driveMotor.requestVoltage(Volts.of(edu.wpi.first.math.MathUtil.clamp(requested, -cap, cap)));
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    double volts = turn.calculate(module.getSteerAbsoluteFacing().getRadians(), rotation.getRadians());
    turnMotor.requestVoltage(Volts.of(volts));
  }
}
