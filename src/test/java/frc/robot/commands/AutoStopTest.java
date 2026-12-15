package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.MapleDriveSim;
import frc.robot.subsystems.vision.Vision;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

class AutoStopTest {
  // Recreate a one-meter 2 m/s, 5 m/s^2 rest-to-rest move independent of user edits.
  private static RefinedAuto.Leg straight() {
    var samples = new ArrayList<choreo.trajectory.SwerveSample>();
    for (int i = 0; i <= 45; ++i) {
      double t = i * 0.02;
      double remaining = 0.9 - t;
      double x = t < 0.4 ? 2 + 2.5*t*t : t < 0.5 ? 2.4 + 2*(t-0.4) : 3 - 2.5*remaining*remaining;
      double v = Math.min(2, 5 * Math.min(t, remaining));
      samples.add(new choreo.trajectory.SwerveSample(t, x, 4, 0, v, 0, 0,
          t < 0.4 ? 5 : t < 0.5 ? 0 : -5, 0, 0, new double[4], new double[4]));
    }
    var path = new choreo.trajectory.Trajectory<>("Straight", samples, List.of(0), List.of());
    return new RefinedAuto.Leg("Straight", BenchmarkTiming.authored(path), path.getPoses(), List.of());
  }

  @Test
  void measuresBrakingThroughHoldAndCoast() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero));
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      drive.periodic();
      var vision = new Vision(drive, sim);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      var leg = straight();
      double control = 0, overshoot = 0, retreat = 0, rms = 0;
      int trials = 5;
      for (int trial = 0; trial < 2 * trials; ++trial) {
        boolean tuned = trial % 2 == 0;
        double preview = tuned ? RefinedAuto.STOP_PREVIEW_SECONDS : 0;
        var auto = new RefinedAuto(drive, sim, List.of(leg), event -> {}, preview);
        auto.initialize();
        double peak = 2, back = 0, squares = 0;
        boolean done = false;
        for (int i = 0; i < 100; i++) {
          drive.periodic();
          vision.periodic();
          if (!done) {
            auto.execute();
            if (auto.isFinished()) {
              auto.end(false);
              done = true;
            }
          }
          double x = sim.pose().getX();
          peak = Math.max(peak, x);
          back = Math.max(back, peak - x);
          if (i >= 1 && i <= 46) squares += Math.pow(x - leg.timing().sample((i-1)*.02).x, 2);
          SimHooks.stepTiming(.02);
          sim.step();
        }
        assertTrue(done);
        double over = Math.max(0, peak - 3);
        if (tuned) {
          overshoot += over;
          retreat += back;
          rms += Math.sqrt(squares / 46);
          assertTrue(over < 0.035 && back < 0.035, "overshoot=" + over + " retreat=" + back);
          assertTrue(Math.hypot(sim.pose().getX() - 3, sim.pose().getY() - 4) < 0.035,
              sim.pose().toString());
        } else {
          control += over;
        }
        System.out.printf("BRAKE lead=%.3f over=%.5f back=%.5f end=%.5f rms=%.5f%n",
            preview, Math.max(0, peak-3), back, sim.pose().getX()-3, Math.sqrt(squares/46));
      }
      assertTrue(overshoot < control * 0.5, "mean control=" + control/trials + " tuned=" + overshoot/trials);
      assertTrue(overshoot / trials < 0.015, "mean overshoot=" + overshoot/trials);
      assertTrue(retreat / trials < 0.015, "mean retreat=" + retreat/trials);
      assertTrue(rms / trials < 0.032, "mean tracking RMS=" + rms/trials);
    } finally {
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
