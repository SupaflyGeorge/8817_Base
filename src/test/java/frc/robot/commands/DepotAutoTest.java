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

class DepotAutoTest {
  @Test
  void collectsAndScoresOnBothAlliances() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    var scheduler = CommandScheduler.getInstance();
    try {
      var legs = RefinedAuto.prepare(List.of("8817/DepotCollect", "8817/DepotReturn"), true);
      assertEquals("IntakeOn", legs.get(0).cues().get(0).name());
      assertEquals("IntakeOff", legs.get(1).cues().get(0).name());
      var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero));
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      drive.periodic();
      var vision = new Vision(drive, sim);
      var practice = new IntakeIOSim(sim::pose);
      practice.setChassis(sim::pose3d, sim::fieldVelocity);
      var intake = new Intake(practice);
      var pad = new XboxController(0);
      var buttons = new XboxControllerSim(pad);
      var selected = RefinedAuto.depot(drive, sim, intake, practice, vision);
      var match = new SimMatch(practice, intake, drive, pad, () -> selected);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setAutonomous(false);
      int passes = 0, staged = 0;
      for (int trial = 0; trial < 4; trial++) {
        boolean red = trial % 2 == 1;
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
        practice.setRedAlliance(() -> red);
        int peak = 0, samples = 0;
        double squares = 0, elapsed = 0;
        for (int n = 0; n <= 1000; n++) {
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
          peak = Math.max(peak, intake.count());
          elapsed = n * .02;
          double t = elapsed - .02;
          for (var leg : legs) {
            if (t >= 0 && t <= leg.timing().duration()) {
              var goal = leg.timing().sample(t).getPose();
              if (red) goal = RefinedAuto.flip(goal);
              squares += Math.pow(goal.getTranslation().getDistance(sim.pose().getTranslation()), 2);
              samples++;
            }
            t -= leg.timing().duration() + .40;
          }
          if (!selected.isScheduled()) break;
          SimHooks.stepTiming(.02);
          sim.step();
        }
        double rms = Math.sqrt(squares / samples);
        System.out.printf("DEPOT trial=%d red=%s collected=%d scored=%d time=%.2f rms=%.4f pose=%s%n",
            trial, red, peak - 8, practice.points(), elapsed, rms, sim.pose());
        if (peak > 8 && practice.points() > 8 && elapsed < 20 && practice.finishedFeeding()
            && rms < .15) passes++;
        buttons.setBackButton(true);
        buttons.notifyNewData();
        DriverStation.refreshData();
        match.tick(0, false, 0);
        assertTrue(match.practice());
        SimHooks.stepTiming(.02);
        sim.step();
      }
      assertEquals(4, staged);
      assertEquals(4, passes);
    } finally {
      scheduler.cancelAll();
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
