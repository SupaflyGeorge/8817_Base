package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.*;
import java.util.List;
import org.junit.jupiter.api.Test;

class RearFuelTest {
  @Test
  void releasesFromRearAndRetainsFieldHeadingUntilLanding() {
    for (double degrees : new double[] {0, 90, 180, -90}) {
      var robot = new Pose2d[] {new Pose2d(6, 4, Rotation2d.fromDegrees(degrees))};
      var sim = new IntakeIOSim(() -> robot[0]);
      var in = new IntakeIO.IntakeIOInputs();
      sim.reset(List.of(robot[0].transformBy(new Transform2d(0.5, 0, Rotation2d.kZero)).getTranslation()));
      sim.setDeployed(true);
      sim.setRollerVolts(9);
      for (int n = 0; n < 50; n++) sim.updateInputs(in);
      assertEquals(1, in.hopperCount);
      sim.setRollerVolts(0);
      sim.setScoring(true, false);
      for (int n = 0; n < 10; n++) sim.updateInputs(in);
      assertEquals(0, sim.airborne().length);
      for (int n = 0; n < 10; n++) sim.updateInputs(in);
      assertEquals(0, in.hopperCount);
      assertEquals(1, sim.airborne().length);
      var release = robot[0];
      robot[0] = new Pose2d();
      for (int n = 0; n < 15; n++) sim.updateInputs(in);
      var local = sim.airborne()[0].toPose2d().relativeTo(release);
      assertTrue(local.getX() < -1);
      assertEquals(0, local.getY(), 1e-8);
      assertTrue(sim.airborne()[0].getZ() > 2);
      for (int n = 0; n < 60; n++) sim.updateInputs(in);
      assertEquals(1, sim.fieldPieces().length);
      assertEquals(0, sim.airborne().length);
      assertTrue(sim.fieldPieces()[0].toPose2d().relativeTo(release).getX() < -4);
    }
  }
}
