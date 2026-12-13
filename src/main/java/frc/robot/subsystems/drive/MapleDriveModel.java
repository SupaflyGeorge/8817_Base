package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.generated.TunerConstants;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;

/** Builds an isolated model. The caller owns arena registration and stepping. */
public final class MapleDriveModel {
  private MapleDriveModel() {}

  static DriveTrainSimulationConfig config() {
    return config(RobotPhysics.MASS_KG, RobotPhysics.WHEEL_COF);
  }

  static DriveTrainSimulationConfig config(double mass, double friction) {
    var module = TunerConstants.FrontLeft;
    var modules =
        new SwerveModuleSimulationConfig(
            DCMotor.getKrakenX60Foc(1),
            DCMotor.getKrakenX44Foc(1),
            module.DriveMotorGearRatio,
            module.SteerMotorGearRatio,
            Volts.of(module.DriveFrictionVoltage),
            Volts.of(module.SteerFrictionVoltage),
            Meters.of(module.WheelRadius),
            KilogramSquareMeters.of(module.SteerInertia),
            friction);

    return DriveTrainSimulationConfig.Default()
        .withRobotMass(Kilograms.of(mass))
        .withBumperSize(Meters.of(RobotPhysics.LENGTH_X_METERS), Meters.of(RobotPhysics.WIDTH_Y_METERS))
        .withCustomModuleTranslations(Drive.getModuleTranslations())
        .withSwerveModule(modules);
  }

  public static SwerveDriveSimulation create(Pose2d initialPose) {
    return new SwerveDriveSimulation(config(), initialPose);
  }
}
