package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj.simulation.*;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.subsystems.drive.*;
import org.junit.jupiter.api.Test;

class SimMatchTest {
  @Test
  void runsSelectedCommandAndHandsBackDriverControl() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      var sim = new MapleDriveSim(new Pose2d());
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      var practice = new IntakeIOSim(sim::pose);
      var intake = new Intake(practice);
      var pad = new XboxController(0);
      var buttons = new XboxControllerSim(pad);
      var selected = Commands.run(() -> {}, drive);
      var match = new SimMatch(practice, intake, drive, pad, () -> selected);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setGameSpecificMessage("R");
      buttons.setStartButton(true);
      buttons.notifyNewData();
      DriverStation.refreshData();
      match.tick(0, false, 0);
      assertTrue(selected.isScheduled());
      assertFalse(match.driver());
      buttons.setStartButton(false);
      buttons.notifyNewData();
      DriverStation.refreshData();
      SimHooks.stepTiming(20.01);
      match.tick(0, false, 0);
      assertFalse(selected.isScheduled());
      assertFalse(match.driver());
      SimHooks.stepTiming(3);
      match.tick(0, false, 0);
      assertTrue(match.driver());
      SimHooks.stepTiming(140);
      match.tick(0, false, 0);
      assertFalse(match.driver());
      buttons.setBackButton(true);
      buttons.notifyNewData();
      DriverStation.refreshData();
      match.tick(0, false, 0);
      assertTrue(match.practice());
    } finally {
      CommandScheduler.getInstance().cancelAll();
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
