package frc.robot.subsystems.drive;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.generated.TunerConstants;

/** SIM only. Signed wheel m/s to additional drive volts, independent of velocity feedback. */
public final class AccelerationFeedforward {
  private AccelerationFeedforward() {}

  public static final double SELECTED_SCALE = 0.25;
  private static final DCMotor MOTOR = DCMotor.getKrakenX60Foc(1);

  // F = ma/4, shaft torque = F*r/G, delta V = R*torque/Kt. Ignore drivetrain losses.
  public static final double KA = RobotPhysics.MASS_KG * TunerConstants.FrontLeft.WheelRadius
      * MOTOR.rOhms / (4 * TunerConstants.FrontLeft.DriveMotorGearRatio * MOTOR.KtNMPerAmp);

  public static double checked(double scale) {
    if (!Double.isFinite(scale) || scale < 0 || scale > 1.25) {
      throw new IllegalArgumentException("Gain scale outside 0..1.25");
    }
    return scale;
  }

  /** A new command gets fresh history. Never differentiate across starts or stops. */
  static final class History {
    private final double[] previous = new double[4];
    private boolean ready;

    double[] next(SwerveModuleState[] targets) {
      double[] acceleration = new double[4];
      for (int i = 0; i < 4; i++) {
        double speed = targets[i].speedMetersPerSecond;
        if (!Double.isFinite(speed)) throw new IllegalArgumentException("Invalid wheel speed");
        if (ready) acceleration[i] = (speed - previous[i]) / SwerveLimiter.DT;
        previous[i] = speed;
      }
      ready = true;
      return acceleration;
    }
  }
}
