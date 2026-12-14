package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj.simulation.*;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.intake.*;
import frc.robot.subsystems.vision.Vision;
import java.util.List;
import org.junit.jupiter.api.Test;

class MatchAutoTest {
  @Test
  void startsPickupAndScoresWithMatchField() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      var legs = RefinedAuto.prepare(List.of("BenchStraight", "BenchSCurve"));
      var original = RefinedAuto.prepare(List.of("BenchStraight"), true).get(0);
      assertEquals(1.20, original.timing().duration(), 1e-8);
      assertEquals(0.60, original.cues().get(0).time(), 1e-8);
      var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero));
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      drive.periodic();
      var vision = new Vision(drive, sim);
      var practice = new IntakeIOSim(sim::pose);
      practice.setChassis(sim::pose3d, sim::fieldVelocity);
      var intake = new Intake(practice);
      var pad = new XboxController(0);
      var buttons = new XboxControllerSim(pad);
      var selected = RefinedAuto.pickup(drive, sim, legs, intake, practice)
          .andThen(RefinedAuto.score(drive, intake, practice, vision));
      var match = new SimMatch(practice, intake, drive, pad, () -> selected);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setAutonomous(false);
      buttons.setStartButton(true);
      buttons.notifyNewData();
      DriverStation.refreshData();
      int peak = 0;
      for (int n = 0; n < 550; n++) {
        match.tick(0, false, 0);
        CommandScheduler.getInstance().run();
        SimHooks.stepTiming(0.02);
        sim.step();
        peak = Math.max(peak, intake.count());
        if (!selected.isScheduled()) break;
      }
      System.out.printf("MATCH_AUTO collected=%d points=%d%n", peak, practice.points());
      assertFalse(selected.isScheduled());
      assertFalse(match.driver());
      assertTrue(peak > 0);
      assertTrue(practice.points() > 0);
    } finally {
      CommandScheduler.getInstance().cancelAll();
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
