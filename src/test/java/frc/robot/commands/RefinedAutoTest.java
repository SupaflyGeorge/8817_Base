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

class RefinedAutoTest {
  @Test
  void runsBlueFullCourse() {
    run(false, 4);
  }

  static void run(boolean red, int length) {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      var all = RefinedAuto.prepare(ChoreoBenchmark.ROUTES);
      assertThrows(IllegalArgumentException.class, () -> RefinedAuto.prepare(List.of()));
      assertThrows(IllegalArgumentException.class,
          () -> RefinedAuto.prepare(List.of("BenchStraight", "BenchRotate")));
      var legs = all.subList(0, length);
      var first = legs.get(0);
      assertEquals(1, first.cues().size());
      double marker = first.cues().get(0).time();
      System.out.printf("MARKER time=%.9f source=%.9f x=%.9f%n", marker,
          first.timing().sourceTime(marker), first.timing().sample(marker).x);
      assertEquals(0.600, first.timing().sourceTime(marker), 1e-9);
      assertEquals(2.625, first.timing().sample(marker).x, 0.001);
      for (int i = 0; i <= 120; i++) {
        double source = i / 100.0;
        assertEquals(source, first.timing().sourceTime(first.timing().eventTime(source)), 1e-9);
      }
      assertThrows(IllegalArgumentException.class, () -> first.timing().eventTime(-0.1));
      assertTrue(marker < 0.60);
      var s = all.get(2).timing().sample(0.4);
      var flipped = RefinedAuto.flip(s);
      assertEquals(s.getPose(), RefinedAuto.flip(flipped).getPose());
      assertEquals(-s.vx, flipped.vx);
      assertEquals(s.omega, flipped.omega);
      assertEquals(-s.ax, flipped.ax);
      assertEquals(s.alpha, flipped.alpha);
      var sim = new MapleDriveSim(new Pose2d(2, 4, Rotation2d.kZero));
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      drive.periodic();
      var vision = new Vision(drive, sim);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      var events = new ArrayList<String>();
      var auto = new RefinedAuto(drive, sim, legs, events::add);
      auto.initialize();
      for (int i = 0; i < 750 && !auto.isFinished(); i++) {
        drive.periodic();
        vision.periodic();
        auto.execute();
        if (i == 1) {
          Pose2d start = first.poses()[0];
          assertEquals(red ? RefinedAuto.flip(start) : start, drive.getPose());
        }
        if (i > 1 && i < 35) assertEquals((i - 1) * 0.02 >= marker ? 1 : 0, events.size());
        SimHooks.stepTiming(0.02);
        sim.step();
      }
      assertTrue(auto.isFinished());
      auto.end(false);
      assertEquals(List.of("OutboundMidpoint"), events);
      var last = legs.get(length - 1).poses();
      Pose2d target = last[last.length - 1];
      if (red) target = RefinedAuto.flip(target);
      double error = target.getTranslation().getDistance(sim.pose().getTranslation());
      double yaw = Math.abs(target.getRotation().minus(sim.pose().getRotation()).getDegrees());
      System.out.printf("AUTO_RESULT red=%s legs=%d error=%.4f yaw=%.3f%n", red, length, error, yaw);
      assertTrue(error < 0.05 && yaw < 2);
      auto.initialize();
      for (int i = 0; i < 15; i++) {
        drive.periodic();
        auto.execute();
        SimHooks.stepTiming(0.02);
        sim.step();
      }
      auto.end(true);
      assertEquals(1, events.size());
      for (var state : drive.copyTargets()) assertEquals(0, state.speedMetersPerSecond, 1e-8);
    } finally {
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
