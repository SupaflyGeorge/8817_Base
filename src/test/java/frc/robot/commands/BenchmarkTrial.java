package frc.robot.commands;

import com.google.gson.Gson;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.vision.Vision;

/** One fresh JVM per offline trial. Never included in deployed robot code. */
public final class BenchmarkTrial {
  public static void main(String[] args) {
    try {
      run(args[0], Double.parseDouble(args[1]), args[2], Long.parseLong(args[3]));
    } catch (Throwable error) {
      error.printStackTrace();
      System.exit(1);
    }
    System.exit(0);
  }

  static void run(String mode, double scale, String condition, long seed) {
    if (!HAL.initialize(500, 0)) throw new IllegalStateException("HAL");
    SimHooks.pauseTiming();
    System.setProperty("bench.seed", Long.toString(seed));
    if (condition.equals("latency")) System.setProperty("bench.latency", "80");
    double kg = switch (condition) {
      case "heavy" -> 65;
      case "light" -> 50;
      default -> RobotPhysics.MASS_KG;
    };
    double friction = switch (condition) {
      case "slick" -> 1.0;
      case "grip" -> 1.4;
      default -> RobotPhysics.WHEEL_COF;
    };
    boolean study = condition.equals("retimed");
    if (study) {
      kg = Double.parseDouble(System.getProperty("bench.mass"));
      friction = Double.parseDouble(System.getProperty("bench.grip"));
    }
    var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero), kg, friction);
    if (study) sim.setSupplyCap(Double.parseDouble(System.getProperty("bench.volts")));
    if (condition.equals("11V")) sim.setSupplyCap(11);
    if (condition.equals("10V")) sim.setSupplyCap(10);
    var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
    // Read actual starting module azimuths before constructing the limiter, without advancing time.
    drive.periodic();
    drive.setPose(sim.pose());
    var vision = new Vision(drive, sim);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    if (!DriverStation.isAutonomousEnabled()) throw new IllegalStateException("Disabled");
    var auto = new ChoreoBenchmark(drive, sim, !mode.equals("CONTROL"), scale);
    auto.stress(mode.startsWith("REFINED") ? "refined" : condition);
    auto.initialize();
    for (int i = 0; i < 750 && !auto.isFinished(); i++) {
      drive.periodic();
      vision.simulateDropout(condition.equals("dropout") && i >= 400 && i < 500);
      vision.periodic();
      auto.execute();
      SimHooks.stepTiming(0.02);
      sim.step();
    }
    auto.end(!auto.isFinished());
    if (auto.results().size() != 4) throw new IllegalStateException("Incomplete trial");
    var report = new java.util.LinkedHashMap<>(auto.metrics().report());
    if (study || condition.equals("normal")) {
      if (mode.endsWith("+FF") && scale != AccelerationFeedforward.SELECTED_SCALE) {
        throw new IllegalArgumentException("Unexpected FF scale");
      }
      for (var leg : auto.results()) {
        report.put(leg.name() + "YawDeg", leg.headingDeg());
        report.put(leg.name() + "EndpointM", leg.endpoint());
        report.put(leg.name() + "RmsM", leg.rms());
        report.put(leg.name() + "EstimatedRmsM", leg.estimatedRms());
      }
    }
    System.out.println("TRIAL_JSON " + new Gson().toJson(report));
  }
}
