package frc.robot.subsystems.drive;

import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.generated.TunerConstants;

/** One command owns one sequence. No persistent mode switch on the drivetrain. */
public final class SwerveLimiter {
  static final double DT = 0.020;
  // Reserve 25% of the nominal X44 free rate for loading. Validate on hardware.
  public static final double STEER_RAD_PER_SEC =
      0.75 * DCMotor.getKrakenX44Foc(1).freeSpeedRadPerSec / TunerConstants.FrontLeft.SteerMotorGearRatio;
  private final SwerveSetpointGenerator generator = new SwerveSetpointGenerator(
      Drive.configForCurrent(ModuleIOSim.DRIVE_LIMIT_AMPS), STEER_RAD_PER_SEC);
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(Drive.getModuleTranslations());
  public static final double MAX_STEP = RobotPhysics.WHEEL_COF * 9.80665 * DT;
  private SwerveSetpoint previous;
  final AccelerationFeedforward.History history = new AccelerationFeedforward.History();

  SwerveLimiter(SwerveModuleState[] measured) {
    previous = new SwerveSetpoint(kinematics.toChassisSpeeds(measured), measured,
        DriveFeedforwards.zeros(measured.length));
  }

  SwerveSetpoint generate(ChassisSpeeds request, double voltage, SwerveModuleState[] measured) {
    // Pass continuous robot-relative speeds. PathPlanner discretizes internally.
    var candidate = generator.generateSetpoint(previous, request, null, DT, voltage);
    var states = new SwerveModuleState[measured.length];
    double maxAngle = STEER_RAD_PER_SEC * DT;
    for (int i = 0; i < states.length; i++) {
      var before = previous.moduleStates()[i];
      var desired = candidate.moduleStates()[i];
      // Guard the final angular step, including near-zero wheel speeds and angle wrap.
      double delta = desired.angle.minus(before.angle).getRadians();
      Rotation2d angle = before.angle.plus(Rotation2d.fromRadians(
          MathUtil.clamp(delta, -maxAngle, maxAngle)));
      // Project onto the scheduled direction, then compensate measured steering lag once.
      double aligned = desired.speedMetersPerSecond * angle.minus(desired.angle).getCos()
          * Math.max(0, angle.minus(measured[i].angle).getCos());
      double speed = before.speedMetersPerSecond + MathUtil.clamp(
          aligned - before.speedMetersPerSecond, -MAX_STEP, MAX_STEP);
      states[i] = new SwerveModuleState(speed, angle);
    }
    // Carry forward exactly the targets sent to IO. Compute acceleration from these states downstream.
    previous = new SwerveSetpoint(kinematics.toChassisSpeeds(states), states,
        DriveFeedforwards.zeros(states.length));
    return previous;
  }
}
