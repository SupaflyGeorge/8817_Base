package frc.robot.subsystems.drive;

import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.generated.TunerConstants;

/** One command owns one sequence. No persistent mode switch on the drivetrain. */
public final class SwerveLimiter {
  static final double DT = 0.020;
  // Reserve 25% of the nominal X44 free rate for loading. Validate on hardware.
  static final double STEER_RAD_PER_SEC =
      0.75 * DCMotor.getKrakenX44Foc(1).freeSpeedRadPerSec / TunerConstants.FrontLeft.SteerMotorGearRatio;
  private final SwerveSetpointGenerator generator = new SwerveSetpointGenerator(
      Drive.configForCurrent(ModuleIOSim.DRIVE_LIMIT_AMPS), STEER_RAD_PER_SEC);
  private SwerveSetpoint previous;

  SwerveLimiter(SwerveModuleState[] measured) {
    var kinematics = new SwerveDriveKinematics(Drive.getModuleTranslations());
    previous = new SwerveSetpoint(kinematics.toChassisSpeeds(measured), measured,
        DriveFeedforwards.zeros(measured.length));
  }

  SwerveSetpoint generate(ChassisSpeeds request, double voltage) {
    // PathPlanner discretizes internally. Feedforwards are intentionally excluded from this A/B.
    previous = generator.generateSetpoint(previous, request, null, DT, voltage);
    return previous;
  }
}
