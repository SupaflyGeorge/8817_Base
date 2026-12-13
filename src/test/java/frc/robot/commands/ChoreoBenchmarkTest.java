package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.vision.Vision;
import org.junit.jupiter.api.Test;

class ChoreoBenchmarkTest {
  @Test
  void tracksAllFourLegsUsingVisionWithoutPoseResets() {
    runBenchmark(false);
  }

  static void runBenchmark(boolean constrained) {
    runBenchmark(constrained, 0);
  }

  static void runBenchmark(boolean constrained, double scale) {
    runBenchmark(constrained, scale, "normal");
  }

  static void runBenchmark(boolean constrained, double scale, String timing) {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      // Stay in the open X corridor between tower uprights and hub, even when rotated.
      for (var path : ChoreoBenchmark.loadPaths()) {
        for (var sample : path.samples()) {
          assertTrue(sample.x >= 1.75 && sample.x <= 3.40, path.name());
          assertTrue(sample.y >= 2.3 && sample.y <= 5.7, path.name());
        }
      }
      var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero));
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      // Read actual starting module azimuths before constructing the limiter, without advancing time.
      drive.periodic();
      drive.setPose(sim.pose());
      var vision = new Vision(drive, sim);
      // Disabled periodic() stops the modules and resets steering PID history every tick.
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      assertTrue(DriverStation.isAutonomousEnabled());
      var auto = new ChoreoBenchmark(drive, sim, constrained, scale);
      auto.stress(timing);
      auto.initialize();
      for (int i = 0; i < 750 && !auto.isFinished(); i++) {
        drive.periodic();
        vision.periodic();
        auto.execute();
        SimHooks.stepTiming(0.02);
        sim.step();
      }
      auto.end(!auto.isFinished());
      assertTrue(auto.isFinished());
      assertEquals(4, auto.results().size());
      double peakExtra = auto.metrics().report().get("peakExtraVolts");
      if (scale > 0) {
        assertTrue(peakExtra > 0 && peakExtra <= scale * AccelerationFeedforward.KA
            * SwerveLimiter.MAX_STEP / 0.02 + 1e-8);
      } else {
        assertEquals(0, peakExtra);
      }
      for (var r : auto.results()) {
        if (constrained) {
          double cap = timing.equals("refined") ? SwerveLimiter.REFINED_STEER_RATE
              : SwerveLimiter.STEER_RAD_PER_SEC;
          assertTrue(r.steerRate() <= cap + 1e-6, r.toString());
          assertTrue(r.wheelStep() <= SwerveLimiter.MAX_STEP + 1e-6, r.toString());
        }
        assertTrue(Double.isFinite(r.rms()));
        if (timing.equals("fast")) continue;
        assertTrue(r.pass(), r.toString());
        assertTrue(r.rms() < 0.20 && r.estimatedRms() < 0.20, r.toString());
      }
    } finally {
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
