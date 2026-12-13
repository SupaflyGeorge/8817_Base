package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.subsystems.drive.*;
import org.junit.jupiter.api.Test;

class LocalizationBenchmarkTest {
  @Test
  void scoresMotionAndRequiresSustainedRecovery() {
    var s = new LocalizationScore();
    var zero = new Pose2d();
    for (int i = 0; i < 20; i++) {
      s.moving(new Pose2d(i == 19 ? 0.3 : 0.1, 0, Rotation2d.kZero), zero, i < 10);
    }
    for (int i = 0; i < 20; i++) s.recovery(i, i == 9 ? 0.2 : 0.01);
    var r = s.result();
    assertEquals(Math.sqrt(0.014), r.rms(), 1e-8);
    assertEquals(0.1, r.p95(), 1e-8);
    assertEquals(0.3, r.max(), 1e-8);
    assertEquals(0.5, r.coverage(), 1e-8);
    assertEquals(0.38, r.recoverySeconds(), 1e-8);
    assertFalse(r.pass());
  }

  @Test
  void runsAllConfigurationsOnOneChassis() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero));
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      drive.setPose(sim.pose());
      var vision = new Vision(drive, sim);
      var benchmark = new LocalizationBenchmark(drive, sim, vision);
      benchmark.initialize();
      for (int i = 0; i < 700; i++) {
        drive.periodic();
        vision.periodic();
        benchmark.execute();
        SimHooks.stepTiming(0.02);
        sim.step();
      }
      assertTrue(benchmark.isFinished());
      benchmark.end(false);
      for (int count = 2; count <= 4; count++) {
        var r = benchmark.result(count);
        assertTrue(Double.isFinite(r.rms()));
        assertTrue(r.coverage() > 0);
        assertTrue(r.recoverySeconds() > 0, "Expected recovery with " + count + " cameras");
      }
    } finally {
      SimHooks.resumeTiming();
    }
  }
}
