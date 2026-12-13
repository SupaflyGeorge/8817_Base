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
  public static final double REFINED_STEER_RATE = 16.0;
  private final double steerRate;
  private final double alignmentThreshold;
  private final SwerveSetpointGenerator generator;
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(Drive.getModuleTranslations());
  public static final double MAX_STEP = RobotPhysics.WHEEL_COF * 9.80665 * DT;
  private SwerveSetpoint previous;
  final AccelerationFeedforward.History history = new AccelerationFeedforward.History();

  SwerveLimiter(SwerveModuleState[] measured) {
    this(measured, false);
  }

  SwerveLimiter(SwerveModuleState[] measured, boolean refined) {
    // Keep the refined profile unchanged. A 1.2 cm nominal hold correction starts at 0.06 m/s.
    alignmentThreshold = refined ? 0.12 : 0.04;
    steerRate = refined ? Math.min(REFINED_STEER_RATE, STEER_RAD_PER_SEC) : STEER_RAD_PER_SEC;
    generator = new SwerveSetpointGenerator(
        Drive.configForCurrent(ModuleIOSim.DRIVE_LIMIT_AMPS), steerRate);
    previous = new SwerveSetpoint(kinematics.toChassisSpeeds(measured), measured,
        DriveFeedforwards.zeros(measured.length));
  }

  /** Independent baseline for scoring the first command against the measured initial state. */
  public SwerveModuleState[] copyInitialStates() {
    return java.util.Arrays.stream(previous.moduleStates())
        .map(s -> new SwerveModuleState(s.speedMetersPerSecond, s.angle))
        .toArray(SwerveModuleState[]::new);
  }

  SwerveSetpoint generate(ChassisSpeeds request, double voltage, SwerveModuleState[] measured) {
    // Pass continuous robot-relative speeds. PathPlanner discretizes internally.
    var candidate = generator.generateSetpoint(previous, request, null, DT, voltage);
    var launch = kinematics.toSwerveModuleStates(request);
    var states = new SwerveModuleState[measured.length];
    double maxAngle = steerRate * DT;
    for (int i = 0; i < states.length; i++) {
      var before = previous.moduleStates()[i];
      var desired = candidate.moduleStates()[i];
      // Guard the final angular step, including near-zero wheel speeds and angle wrap.
      Rotation2d direction = desired.angle;
      if (Math.abs(before.speedMetersPerSecond) < 0.20
          && Math.abs(desired.speedMetersPerSecond) < 0.20
          && launch[i].speedMetersPerSecond > alignmentThreshold) {
        // At low speed, aim along the requested vector even if the generator is still braking.
        // Leave wheel speed to the generator and project it onto the bounded steering direction.
        launch[i].optimize(before.angle);
        direction = launch[i].angle;
      }
      double delta = direction.minus(before.angle).getRadians();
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
