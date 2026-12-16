package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.vision.Vision;
import org.junit.jupiter.api.Test;

class NavigationTest {
  private static void tick(MapleDriveSim sim) throws InterruptedException {
    CommandScheduler.getInstance().run();
    SimHooks.stepTiming(.02);
    sim.step();
    // AD* computes on a real background thread independent of the paused FPGA clock.
    Thread.sleep(2);
  }

  @Test
  void driverThresholds() {
    assertFalse(Navigation.manual(.05, .05, .05, 0));
    assertTrue(Navigation.manual(.12, .12, 0, 0));
    assertTrue(Navigation.manual(0, 0, -.2, 0));
    assertTrue(Navigation.manual(0, 0, 0, .7));
  }

  @Test
  void approachesAndHandsBackDrive() throws Exception {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    var scheduler = CommandScheduler.getInstance();
    try {
      var start = new Pose2d(2.50, 3.6, Rotation2d.kZero);
      var sim = new MapleDriveSim(start);
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      drive.periodic();
      drive.setPose(start);
      new Vision(drive, sim);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setAutonomous(false);
      int passes = 0;
      for (boolean red : new boolean[] {false, true}) {
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        var origin = red ? RefinedAuto.flip(start) : start;
        sim.placeForAuto(origin);
        for (int i = 0; i < 3; i++) tick(sim);
        drive.setPose(origin);
        for (var goal : Navigation.Goal.values()) {
          var command = Navigation.to(drive, goal);
          scheduler.schedule(command);
          int ticks = 0;
          while (command.isScheduled() && ticks++ < 620) tick(sim);
          var delta = sim.pose().relativeTo(goal.pose(red));
          double error = delta.getTranslation().getNorm();
          double yaw = Math.abs(delta.getRotation().getDegrees());
          var status = SmartDashboard.getString("Navigation/Status", "");
          System.out.printf("NAV red=%s %s %s %.2fs error=%.4fm yaw=%.2f%n",
              red, goal, status, ticks * .02, error, yaw);
          if (status.equals("Arrived") && error < .10 && yaw < 5 && !command.isScheduled()) passes++;
        }
      }
      boolean[] override = {false};
      var command = Navigation.to(drive, Navigation.Goal.DEPOT, () -> override[0]);
      scheduler.schedule(command);
      for (int i = 0; i < 30; i++) tick(sim);
      assertTrue(command.isScheduled());
      override[0] = true;
      tick(sim);
      assertFalse(command.isScheduled());
      assertEquals("Cancelled", SmartDashboard.getString("Navigation/Status", ""));
      for (var wheel : drive.copyTargets()) assertEquals(0, wheel.speedMetersPerSecond, 1e-8);
      var target = Navigation.Goal.DEPOT.pose(true);
      SmartDashboard.putNumberArray(Navigation.OBSTACLES, new double[] {
          target.getX(), target.getY(), target.getX()+.1, target.getY()+.1});
      override[0] = false;
      scheduler.schedule(command);
      tick(sim);
      assertFalse(command.isScheduled());
      assertEquals("Blocked", SmartDashboard.getString("Navigation/Status", ""));
      assertEquals(2 * Navigation.Goal.values().length, passes);
      SmartDashboard.putNumberArray(Navigation.OBSTACLES, new double[0]);
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      var approach = new Pose2d(2.30, 1.10, Rotation2d.kZero);
      sim.placeForAuto(approach);
      for (int i = 0; i < 3; i++) tick(sim);
      drive.setPose(approach);
      var detour = Navigation.to(drive, Navigation.Goal.SCORE);
      scheduler.schedule(detour);
      double closest = Double.POSITIVE_INFINITY;
      int steps = 0;
      while (detour.isScheduled() && steps++ < 620) {
        if (steps == 20) {
          SmartDashboard.putNumberArray(Navigation.OBSTACLES,
              new double[] {2.15, 2.75, 2.45, 3.05});
        }
        tick(sim);
        var at = sim.pose();
        closest = Math.min(closest, Math.hypot(Math.max(0, Math.abs(at.getX() - 2.30) - .15),
            Math.max(0, Math.abs(at.getY() - 2.90) - .15)));
      }
      System.out.printf("NAV detour=%s closest=%.3f time=%.2f%n",
          SmartDashboard.getString("Navigation/Status", ""), closest, steps * .02);
      assertEquals("Arrived", SmartDashboard.getString("Navigation/Status", ""));
      assertTrue(closest > .631, "bumper clearance " + closest);
    } finally {
      scheduler.cancelAll();
      SmartDashboard.putNumberArray(Navigation.OBSTACLES, new double[0]);
      SimHooks.resumeTiming();
      DriverStationSim.resetData();
    }
  }
}
