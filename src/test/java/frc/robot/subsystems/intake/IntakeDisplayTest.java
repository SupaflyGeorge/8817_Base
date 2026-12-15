package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import frc.robot.subsystems.drive.BumpSurface;
import java.util.List;
import org.junit.jupiter.api.Test;

class IntakeDisplayTest {
  @Test
  void movesFromCaptureToRobotRelativeStorageWithoutDuplicatingPieces() {
    var pose = new Pose2d[] {new Pose2d(2, 4, Rotation2d.fromDegrees(90))};
    var sim = new IntakeIOSim(() -> pose[0]);
    var inputs = new IntakeIO.IntakeIOInputs();
    sim.reset(List.of(new Translation2d(2, 4.5)));
    sim.setDeployed(true);
    sim.setRollerVolts(9);
    for (int n = 0; n < 40 && inputs.hopperCount == 0; n++) sim.updateInputs(inputs);
    assertEquals(0, sim.fieldPieces().length);
    assertEquals(1, sim.hopperPieces().length);
    var captured = sim.hopperPieces()[0];
    assertEquals(2, captured.getX(), 1e-8);
    assertEquals(4.5, captured.getY(), 1e-8);
    assertEquals(0.075, captured.getZ(), 1e-8);
    for (int n = 0; n < 20; n++) sim.updateInputs(inputs);
    // The original (5, 2) point is on the blue ramp. Check both coordinate frames.
    pose[0] = new Pose2d(5, 2, Rotation2d.fromDegrees(180));
    var tilted = sim.hopperPieces()[0];
    assertTrue(tilted.getZ() > 0.415);
    var local = tilted.relativeTo(BumpSurface.pose(pose[0]));
    assertEquals(0.1, local.getX(), 1e-8);
    assertEquals(0, local.getY(), 1e-8);
    assertEquals(0.415, local.getZ(), 1e-8);
    pose[0] = new Pose2d(6, 2, Rotation2d.fromDegrees(180));
    var held = sim.hopperPieces()[0];
    assertEquals(5.9, held.getX(), 1e-8);
    assertEquals(2, held.getY(), 1e-8);
    assertEquals(0.415, held.getZ(), 1e-8);
    sim.setRollerVolts(-7);
    for (int n = 0; n < 20; n++) sim.updateInputs(inputs);
    assertEquals(0, sim.hopperPieces().length);
    assertEquals(1, sim.fieldPieces().length);
    sim.stage(pose[0]);
    assertEquals(0, sim.rollerRad());
    assertEquals(3, sim.fieldPieces().length);
  }

  private static void assertTip(IntakeDisplay display, double x, double z) {
    double angle = Math.toRadians(display.arm.getAngle());
    assertEquals(x, 0.2794 + display.arm.getLength() * Math.cos(angle), 1e-8);
    assertEquals(z, 0.21209 + display.arm.getLength() * Math.sin(angle), 1e-8);
  }

  @Test
  void drawsPivotRollerAndJamFromInputs() {
    assertTrue(HAL.initialize(500, 0));
    var display = new IntakeDisplay();
    var inputs = new IntakeIO.IntakeIOInputs();
    display.update(inputs, 0);
    assertTip(display, 0.09226153, 0.45755334);
    inputs.pivotPositionRad = Math.PI / 2;
    inputs.jammed = true;
    display.update(inputs, Math.PI / 2);
    assertTip(display, 0.550198434, 0.063964154);
    assertEquals(-156 - 90, display.arm.getAngle() + display.spoke.getAngle(), 1e-8);
    assertEquals(255, display.arm.getColor().red);
    display.view.close();
  }
}
