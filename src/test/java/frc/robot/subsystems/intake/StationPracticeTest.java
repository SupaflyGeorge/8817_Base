package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj.simulation.*;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.subsystems.drive.*;
import org.junit.jupiter.api.Test;

class StationPracticeTest {
  private void mode(boolean enabled, boolean auto) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(auto);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
  }

  @Test
  void followsStationEdgesWithoutControllerStartOrAutoOvertime() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      var sim = new MapleDriveSim(new Pose2d());
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      var practice = new IntakeIOSim(sim::pose);
      var intake = new Intake(practice);
      var pad = new XboxController(0);
      var buttons = new XboxControllerSim(pad);
      buttons.setStartButton(false);
      var selected = new SimMatch.FullRun(Commands.run(() -> {}, drive));
      var match = new SimMatch(practice, intake, drive, pad,
          () -> { throw new AssertionError("Station auto must not reselect a command"); });
      mode(true, true);
      match.beginStationAuto(selected);
      assertFalse(selected.isScheduled());
      selected.schedule();
      match.tick(0, false, 0);
      assertEquals("Auto", match.phase());
      assertTrue(selected.isScheduled());
      SimHooks.stepTiming(20.01);
      mode(false, true);
      match.tick(0, false, 0);
      assertFalse(selected.isScheduled());
      assertEquals("Auto scoring", match.phase());
      assertFalse(match.driver());
      SimHooks.stepTiming(3.1);
      match.tick(0, false, 0);
      assertEquals("Waiting for teleop", match.phase());
      mode(true, false);
      match.tick(0, false, 0);
      assertEquals("Transition", match.phase());
      assertTrue(match.driver());
      SimHooks.stepTiming(10.01);
      for (int i = 1; i <= 4; ++i) {
        match.tick(0, false, 0);
        assertEquals("Shift " + i, match.phase());
        SimHooks.stepTiming(25);
      }
      match.tick(0, false, 0);
      assertEquals("End game", match.phase());
      SimHooks.stepTiming(30);
      mode(false, false);
      match.tick(0, false, 0);
      assertEquals("Final scoring", match.phase());
      assertFalse(match.driver());
      SimHooks.stepTiming(3.1);
      match.tick(0, false, 0);
      assertEquals("Final", match.phase());

      // A second run with a shorter delay still gets the full teleop clock.
      mode(true, true);
      match.beginStationAuto(null);
      SimHooks.stepTiming(19.98);
      mode(false, false);
      match.tick(0, false, 0);
      SimHooks.stepTiming(1);
      mode(true, false);
      match.tick(0, false, 0);
      assertEquals("Transition", match.phase());
      mode(false, false);
      match.tick(0, false, 0);
      assertTrue(match.practice());

      mode(true, true);
      match.beginStationAuto(selected);
      selected.schedule();
      SimHooks.stepTiming(2);
      mode(false, true);
      match.tick(0, false, 0);
      assertFalse(selected.isScheduled());
      assertTrue(match.practice());
    } finally {
      CommandScheduler.getInstance().cancelAll();
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
