package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.Timer;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;

/** Owns one shared chassis and the single arena step per simulation loop. */
public final class MapleDriveSim implements GyroIO {
  private final SwerveDriveSimulation model;
  private final SimulatedArena arena;
  private final ModuleIOSim[] modules = new ModuleIOSim[4];

  public MapleDriveSim(Pose2d start) {
    // With the X44, 26.09:1 reduction and 0.004 kg m^2 inertia, a 4 ms
    // explicit motor step is unstable. Use 1 ms before creating any arena objects.
    SimulatedArena.overrideSimulationTimings(Milliseconds.of(20), 20);
    arena = SimulatedArena.getInstance();
    model = MapleDriveModel.create(start);
    arena.addDriveTrainSimulation(model);
    model.getGyroSimulation().setRotation(start.getRotation());
    for (int i = 0; i < modules.length; i++) {
      modules[i] = new ModuleIOSim(model.getModules()[i]);
    }
  }

  public ModuleIO module(int index) {
    return modules[index];
  }

  public Pose2d pose() {
    return model.getSimulatedDriveTrainPose();
  }

  public void step() {
    arena.simulationPeriodic();
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    var gyro = model.getGyroSimulation();
    inputs.connected = true;
    inputs.yawPosition = gyro.getGyroReading();
    inputs.yawVelocityRadPerSec = gyro.getMeasuredAngularVelocity().in(RadiansPerSecond);
    inputs.odometryYawTimestamps = new double[] {Timer.getFPGATimestamp()};
    inputs.odometryYawPositions = new edu.wpi.first.math.geometry.Rotation2d[] {inputs.yawPosition};
  }
}
