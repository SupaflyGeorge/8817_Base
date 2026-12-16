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

import org.junit.jupiter.api.Test;

class TrenchSwipeTest {
  @Test
  void usesTheLongestFeasibleRouteAndKeepsReleaseAndPoseGuards() {
    assertEquals(AdaptiveCycle.Decision.Full, AdaptiveCycle.choose(0, .24, 10.62, 8.16, 7.32));
    assertEquals(AdaptiveCycle.Decision.Short, AdaptiveCycle.choose(0, .24, 10.60, 8.16, 7.32));
    assertEquals(AdaptiveCycle.Decision.TooLate, AdaptiveCycle.choose(0, .24, 9.76, 8.16, 7.32));
    assertEquals(AdaptiveCycle.Decision.ReturnError, AdaptiveCycle.choose(0, .25, 13, 8.16, 7.32));
    assertEquals(AdaptiveCycle.Decision.HopperNotEmpty, AdaptiveCycle.choose(1, 0, 13, 8.16, 7.32));
    assertEquals(AdaptiveCycle.Decision.TooLate,
        AdaptiveCycle.choose(0, 0, 9, 7.36, Double.POSITIVE_INFINITY));
  }

  @Test
  void collectsAndScoresOnBothAlliances() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    var scheduler = CommandScheduler.getInstance();
    try {
      var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero));
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      drive.periodic();
      var vision = new Vision(drive, sim);
      var practice = new IntakeIOSim(sim::pose);
      practice.setChassis(sim::pose3d, sim::fieldVelocity);
      var intake = new Intake(practice);
      var pad = new XboxController(0);
      var buttons = new XboxControllerSim(pad);
      var cycle = new AdaptiveCycle(drive, sim, intake, practice, vision, true);
      var selected = cycle.command();
      var match = new SimMatch(practice, intake, drive, pad, () -> selected);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setAutonomous(false);
      int passes = 0;
      for (int trial = 0; trial < 7; trial++) {
        boolean red = trial % 2 == 1;
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
        practice.setRedAlliance(() -> red);
        int outbound = 0, returns = 0, shots = 0, firstScore = 0;
        double elapsed = 0, delay = 0;
        boolean stationary = true;
        for (int n = 0; n <= 1000; n++) {
          buttons.setStartButton(n == 0);
          buttons.setBackButton(false);
          buttons.notifyNewData();
          DriverStation.refreshData();
          match.tick(0, false, 0);
          scheduler.run();
          var p = red ? RefinedAuto.flip(sim.pose()) : sim.pose();
          if (Math.abs(p.getX() - BumpSurface.BLUE_X) < .10) {
            if (outbound == returns && Math.abs(p.getY() - 7.30) < .2 && sim.pose3d().getZ() < .01) {
              if (++outbound == 2) firstScore = practice.points();
            } else if (outbound > returns && sim.pose3d().getZ() > .12) {
              returns++;
            }
          }
          if (practice.shots() > shots) {
            stationary &= sim.fieldVelocity().getNorm() <= .08;
            shots = practice.shots();
          }
          // Simulate lost wall-clock time before the last batch, without moving the robot.
          if (trial >= 4 && delay == 0 && shots > 0 && intake.count() > 0 && intake.count() <= 3) {
            delay = (trial == 6 ? 10.65 : 9.63) - n * .02;
            assertTrue(delay > 0);
            SimHooks.stepTiming(delay);
          }
          elapsed = n * .02 + delay;
          if (!selected.isScheduled()) break;
          SimHooks.stepTiming(.02);
          sim.step();
        }
        System.out.printf("TRENCH trial=%d out=%d bumps=%d first=%d final=%d stopped=%s%n",
            trial, outbound, returns, firstScore, practice.points(), stationary);
        if (trial == 6) {
          assertEquals(AdaptiveCycle.Decision.TooLate, cycle.decision());
          assertEquals(1, outbound);
          assertEquals(1, returns);
          assertTrue(stationary && practice.finishedFeeding() && practice.points() > 8);
        } else {
          assertEquals(trial >= 4 ? AdaptiveCycle.Decision.Short : AdaptiveCycle.Decision.Full,
              cycle.decision());
        }
        if (outbound == 2 && returns == 2 && stationary && firstScore > 8
            && practice.points() > firstScore && practice.points() == shots
            && practice.finishedFeeding() && elapsed < 20 && sim.cycleMinimumVolts() >= 9) passes++;
        buttons.setBackButton(true);
        buttons.notifyNewData();
        DriverStation.refreshData();
        match.tick(0, false, 0);
        assertTrue(match.practice());
        SimHooks.stepTiming(.02);
        sim.step();
      }
      assertEquals(6, passes);
    } finally {
      scheduler.cancelAll();
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
