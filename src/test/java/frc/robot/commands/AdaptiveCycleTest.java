package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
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

class AdaptiveCycleTest {
  @Test
  void collectsAndScoresOnBothAlliances() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    var scheduler = CommandScheduler.getInstance();
    try {
      var legs = RefinedAuto.prepare(List.of("8817/CycleDepot", "8817/CycleNeutral"), true);
      assertEquals("IntakeOn", legs.get(0).cues().get(0).name());
      assertEquals("IntakeOff", legs.get(1).cues().get(1).name());
      var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero));
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      drive.periodic();
      var vision = new Vision(drive, sim);
      var practice = new IntakeIOSim(sim::pose);
      practice.setChassis(sim::pose3d, sim::fieldVelocity);
      var intake = new Intake(practice);
      var pad = new XboxController(0);
      var buttons = new XboxControllerSim(pad);
      var cycle = new AdaptiveCycle(drive, sim, intake, practice, vision);
      var selected = cycle.command();
      var match = new SimMatch(practice, intake, drive, pad, () -> selected);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setAutonomous(false);
      int passes = 0, staged = 0;
      int trials = Integer.parseInt(System.getenv().getOrDefault("CYCLE_TRIALS", "4"));
      assertTrue(trials >= 2);
      for (int trial = 0; trial <= trials; trial++) {
        boolean red = trial % 2 == 1;
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
        practice.setRedAlliance(() -> red);
        boolean perturb = trial == trials;
        int priorShots = 0;
        int at20 = 0;
        double elapsed = 0;
        for (int n = 0; n <= 1400; n++) {
          buttons.setStartButton(n == 0);
          buttons.setBackButton(false);
          buttons.notifyNewData();
          DriverStation.refreshData();
          match.tick(0, false, 0);
          scheduler.run();
          if (n == 0) {
            assertEquals(8, practice.hopperPieces().length);
            var fuel = java.util.Arrays.stream(practice.fieldPieces());
            long depot = fuel.filter(p -> red ? p.getX() > 15.9 && p.getY() < 3
                : p.getX() < 0.6 && p.getY() > 5).count();
            System.out.printf("DEPOT red=%s staged=%d total=%d%n", red, depot, practice.fieldPieces().length);
            if (depot == 24) staged++;
          }
          if (practice.shots() > priorShots) {
            assertTrue(sim.fieldVelocity().getNorm() <= .08);
            priorShots = practice.shots();
          }
          // Case after the normal trials: simulate a measured 72 cm shove just before
          // the first hold ends. No pose updates are injected in normal trials.
          if (perturb && n == (int) Math.round((cycle.firstDuration() + .14) / .02)) {
            var displaced = new Pose2d(sim.pose().getX() - .72, sim.pose().getY(), sim.pose().getRotation());
            sim.placeForAuto(displaced);
            drive.setPose(displaced);
          }
          elapsed = n * .02;
          if (elapsed <= 20) at20 = practice.points();
          if (!selected.isScheduled()) break;
          SimHooks.stepTiming(.02);
          sim.step();
        }
        if (perturb) {
          assertTrue(cycle.recovered());
          assertTrue(practice.points() > 8);
          assertTrue(cycle.neutralCount() > 0);
          assertTrue(practice.finishedFeeding());
        } else if (cycle.neutralCount() > 0 && practice.points() > 8 && elapsed < 20
            && practice.finishedFeeding() && sim.cycleMinimumVolts() >= 9) passes++;
        System.out.printf("FUEL20 routine=%s trial=%d red=%s scored=%d final=%d time=%.2f%n",
            getClass().getSimpleName(), trial, red, at20, practice.points(), elapsed);
        buttons.setBackButton(true);
        buttons.notifyNewData();
        DriverStation.refreshData();
        match.tick(0, false, 0);
        assertTrue(match.practice());
        SimHooks.stepTiming(.02);
        sim.step();
      }
      assertEquals(trials + 1, staged);
      assertTrue(passes >= Math.ceil(.95 * trials), "successful cycles=" + passes);

      // Standalone Autonomous must reset without a Start event, and be safe to cancel.
      DriverStationSim.setAutonomous(true);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      scheduler.schedule(selected);
      for (int n = 0; n < 30; n++) {
        scheduler.run();
        SimHooks.stepTiming(.02);
        sim.step();
      }
      assertTrue(selected.isScheduled());
      assertEquals(8, intake.count());
      assertTrue(practice.components()[1].getX() > .5);
      scheduler.cancel(selected);
      for (int n = 0; n < 20; n++) {
        scheduler.run();
        SimHooks.stepTiming(.02);
        sim.step();
      }
      assertEquals(.09226153, practice.components()[1].getX(), 1e-6);
      for (var wheel : drive.copyTargets()) assertEquals(0, wheel.speedMetersPerSecond, 1e-8);
    } finally {
      scheduler.cancelAll();
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
