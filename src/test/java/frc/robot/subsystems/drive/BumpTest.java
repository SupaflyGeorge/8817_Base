package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import org.junit.jupiter.api.Test;

class BumpTest {
  @Test
  void followsBothSidesOfBothHubs() {
    for (double x : new double[] {BumpSurface.BLUE_X, BumpSurface.RED_X}) {
      for (double side : new double[] {-1, 1}) {
        double y = BumpSurface.Y + side * 1.4;
        assertTrue(BumpSurface.pose(new Pose2d(x - 0.30, y, Rotation2d.kZero)).getRotation().getY() < 0);
        assertEquals(0.1654, BumpSurface.pose(new Pose2d(x, y, Rotation2d.kZero)).getZ(), 1e-6);
        assertTrue(BumpSurface.pose(new Pose2d(x + 0.30, y, Rotation2d.kZero)).getRotation().getY() > 0);
        assertTrue(Math.abs(BumpSurface.pose(new Pose2d(x - 0.30, y,
            Rotation2d.fromDegrees(90))).getRotation().getX()) > 0.1);
        assertEquals(0, BumpSurface.pose(new Pose2d(x + 1, y, Rotation2d.kZero)).getZ(), 1e-8);
      }
    }
  }

  @Test
  void drivesAcrossRampButCannotPassThroughHub() {
    assertTrue(HAL.initialize(500, 0));
    var sim = new MapleDriveSim(new Pose2d(3.2, 2.55, Rotation2d.kZero));
    for (int run = 0; run < 3; run++) {
      boolean slow = run == 0;
      double y = run < 2 ? 2.55 : BumpSurface.Y;
      boolean lifted = false;
      sim.placeForAuto(new Pose2d(3.2, y, Rotation2d.kZero));
      double peak = 0, uphill = 0, downhill = 0;
      for (int i = 0; i < (slow ? 155 : 75); i++) {
        for (int m = 0; m < 4; m++) {
          sim.module(m).setTurnPosition(Rotation2d.kZero);
          sim.module(m).setDriveOpenLoop(i < 15 ? 0 : (slow ? 3 : 7));
        }
        sim.step();
        lifted |= sim.airborne();
        peak = Math.max(peak, sim.pose3d().getZ());
        uphill = Math.min(uphill, sim.rampForceNewtons());
        downhill = Math.max(downhill, sim.rampForceNewtons());
      }
      System.out.printf("CROSS y=%.3f finalX=%.3f peak=%.3f%n", y, sim.pose().getX(), peak);
      System.out.printf("RAMP uphill=%.2f downhill=%.2f%n", uphill, downhill);
      if (y < 3) {
        assertTrue(uphill < -30);
        if (slow) assertTrue(downhill > 10);
        else assertTrue(lifted);
        assertEquals(0, sim.pose3d().getZ(), 0.001);
        assertTrue(sim.pose().getX() > 5.6);
        assertTrue(peak > 0.15);
      } else assertTrue(sim.pose().getX() < 4.1);
    }
  }
}
