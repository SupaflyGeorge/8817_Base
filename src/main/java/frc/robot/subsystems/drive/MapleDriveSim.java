package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.generated.TunerConstants;
import static edu.wpi.first.units.Units.Radians;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;

/** Owns one shared chassis and the single arena step per simulation loop. */
public final class MapleDriveSim implements GyroIO {
  private double minimumBusVolts = Double.POSITIVE_INFINITY;
  private boolean cycleActive;

  public double cycleMinimumVolts() { return minimumBusVolts; }

  private final RampDynamics ramp = new RampDynamics();
  private final SwerveDriveSimulation model;
  private final SimulatedArena arena;
  private final ModuleIOSim[] modules = new ModuleIOSim[4];

  private final SwerveDriveOdometry baseline;
  private double[] timestamps = {};
  private double lastTime = Double.NEGATIVE_INFINITY;
  static final int SAMPLES = 5;

  // Last substep in each 4 ms window of the 20 ms arena frame.
  static int index(int sample) {
    return (sample + 1) * 4 - 1;
  }

  public MapleDriveSim(Pose2d start) {
    this(start, RobotPhysics.MASS_KG, RobotPhysics.WHEEL_COF);
  }

  public MapleDriveSim(Pose2d start, double massKg, double friction) {
    // With the X44, 26.09:1 reduction and 0.004 kg m^2 inertia, a 4 ms
    // explicit motor step is unstable. Use 1 ms before creating any arena objects.
    SimulatedArena.overrideSimulationTimings(Milliseconds.of(20), 20);
    // Preserve solid hubs and trenches while allowing wheels to cross all four ramps.
    SimulatedArena.overrideInstance(
        new org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt(false));
    arena = SimulatedArena.getInstance();
    ramp.reset(start);
    model = new SwerveDriveSimulation(MapleDriveModel.config(massKg, friction), start) {
      @Override
      public void simulationSubTick() {
        super.simulationSubTick();
        if (cycleActive) {
          minimumBusVolts = Math.min(minimumBusVolts,
              org.ironmaple.simulation.motorsims.SimulatedBattery.getBatteryVoltage()
                  .in(edu.wpi.first.units.Units.Volts));
        }
        ramp.step(this, massKg);
      }
    };
    arena.addDriveTrainSimulation(model);
    model.getGyroSimulation().setRotation(start.getRotation());
    for (int i = 0; i < modules.length; i++) {
      modules[i] = new ModuleIOSim(model.getModules()[i], () -> timestamps);
    }
    baseline = new SwerveDriveOdometry(new SwerveDriveKinematics(Drive.getModuleTranslations()),
        model.getGyroSimulation().getGyroReading(), positions(), start);
  }

  private SwerveModulePosition[] positions() {
    var result = new SwerveModulePosition[4];
    for (int i = 0; i < result.length; i++) {
      var m = model.getModules()[i];
      result[i] = new SwerveModulePosition(
          m.getDriveWheelFinalPosition().in(Radians) * TunerConstants.FrontLeft.WheelRadius,
          m.getSteerAbsoluteFacing());
    }
    return result;
  }

  public Pose2d baselinePose() {
    return baseline.getPoseMeters();
  }

  public void resetBaseline() {
    baseline.resetPosition(model.getGyroSimulation().getGyroReading(), positions(), pose());
  }

  /** Applies only to the SIM adaptive routine. Restore the normal limit on every exit. */
  public void setCycleLimit(boolean active) {
    cycleActive = active;
    if (active) minimumBusVolts = Double.POSITIVE_INFINITY;
    for (var module : modules) module.setCycleLimit(active);
  }

  public void setSupplyCap(double volts) {
    for (var module : modules) module.setSupplyCap(volts);
  }

  public double[] telemetry(int index) {
    return modules[index].telemetry();
  }

  public ModuleIO module(int index) {
    return modules[index];
  }

  /** Called once when starting a selected SIM routine, never between its legs. */
  public void placeForAuto(Pose2d start) {
    ramp.reset(start);
    model.setSimulationWorldPose(start);
    model.setRobotSpeeds(new edu.wpi.first.math.kinematics.ChassisSpeeds());
    model.getGyroSimulation().setRotation(start.getRotation());
  }

  public edu.wpi.first.math.geometry.Pose3d pose3d() { return ramp.pose(pose()); }

  public double rampForceNewtons() { return ramp.forceX; }

  public boolean airborne() { return ramp.airborne; }

  public edu.wpi.first.math.geometry.Translation2d fieldVelocity() {
    var v = model.getDriveTrainSimulatedChassisSpeedsFieldRelative();
    return new edu.wpi.first.math.geometry.Translation2d(v.vxMetersPerSecond, v.vyMetersPerSecond);
  }

  /** Field-frame contact impulse from a simulated opponent, in N s. */
  public void contact(double x, double y) {
    model.applyImpulse(new org.dyn4j.geometry.Vector2(x, y));
  }

  public Pose2d pose() {
    return model.getSimulatedDriveTrainPose();
  }

  public void step() {
    arena.simulationPeriodic();
    baseline.update(model.getGyroSimulation().getGyroReading(), positions());
    // Stamp the completed batch once so all five sensors share the same clock.
    lastTime = Math.max(Timer.getFPGATimestamp(), lastTime + 0.020);
    timestamps = new double[SAMPLES];
    for (int i = 0; i < SAMPLES; i++) {
      timestamps[i] = lastTime - (SAMPLES - 1 - i) * 0.004;
    }
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    var gyro = model.getGyroSimulation();
    inputs.connected = true;
    inputs.yawPosition = gyro.getGyroReading();
    inputs.yawVelocityRadPerSec = gyro.getMeasuredAngularVelocity().in(RadiansPerSecond);
    inputs.odometryYawTimestamps = timestamps.clone();
    var yaw = gyro.getCachedGyroReadings();
    inputs.odometryYawPositions = new Rotation2d[timestamps.length];
    for (int i = 0; i < timestamps.length; i++) {
      inputs.odometryYawPositions[i] = yaw[index(i)];
    }
  }
}
