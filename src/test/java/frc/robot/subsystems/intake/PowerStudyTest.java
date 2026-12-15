package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.*;
import frc.robot.subsystems.drive.*;
import java.util.Collections;
import org.junit.jupiter.api.Test;

class PowerStudyTest {
  @Test
  void comparesSpinPoliciesOnOneChassis() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      var start = new Pose2d(3.0, 4.034536, Rotation2d.kPi);
      var sim = new MapleDriveSim(start);
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      var io = new IntakeIOSim(sim::pose);
      io.setChassis(sim::pose3d, sim::fieldVelocity);
      io.connectPower();
      var in = new IntakeIO.IntakeIOInputs();
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      for (boolean early : new boolean[] {false, true, true, false}) {
        drive.stop();
        sim.placeForAuto(start);
        io.reset(Collections.nCopies(24, new Translation2d(2.5, start.getY())));
        io.setEarlySpin(early);
        io.setDeployed(true);
        io.setRollerVolts(9);
        double min = 14, peak = 0, first = -1, last = -1, stopped = -1;
        int before = 0;
        for (int n = -160; n < 320; n++) {
          double t = n * .02;
          drive.periodic();
          if (n == 0) {
            assertEquals(24, in.hopperCount);
            io.setDeployed(false);
            io.setRollerVolts(0);
          }
          double vx = n < 0 ? 0 : Math.max(0, Math.min(1.6, Math.min(t * 3.2, (1.3 - t) * 3.2)));
          drive.runVelocity(new ChassisSpeeds(vx, 0, 0));
          if (t >= .8) {
            io.trackHub(HubAssist.solve(sim.pose(), drive.getChassisSpeeds(), false, true));
            if (sim.fieldVelocity().getNorm() <= .08 && stopped < 0) stopped = t;
          }
          io.updateInputs(in);
          if (in.shots > before) {
            assertTrue(sim.fieldVelocity().getNorm() <= .08);
            if (first < 0) first = t;
            last = t;
            before = in.shots;
          }
          SimHooks.stepTiming(.02);
          sim.step();
          if (n >= 0) {
            min = Math.min(min, io.busVolts());
            peak = Math.max(peak, io.supplyAmps());
          }
          if (in.scored == 24) break;
        }
        double rate = (in.shots - io.lastBatch()) / (last - first);
        System.out.printf("POWER early=%s min=%.3f peak=%.1f delay=%.3f rate=%.2f points=%d%n",
            early, min, peak, first - stopped, rate, in.scored);
        assertEquals(24, in.scored);
        assertTrue(first >= stopped && stopped > 0);
        assertTrue(rate >= 15 && rate <= 16);
        assertTrue(min >= 9 && min < 13.5);
      }
    } finally {
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
