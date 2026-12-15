package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.Test;

class IntakeIOSimTest {
  private final IntakeIOSim sim = new IntakeIOSim(Pose2d::new);
  private final IntakeIO.IntakeIOInputs inputs = new IntakeIO.IntakeIOInputs();

  private void tick(int frames) {
    for (int i = 0; i < frames; i++) sim.updateInputs(inputs);
  }

  @Test
  void collectsOnlyBetweenBumperAndCadRollerContactLimit() {
    sim.reset(List.of(new Translation2d(0.40, 0), new Translation2d(0.66, 0),
        new Translation2d(0.64, 0)));
    sim.setDeployed(true);
    sim.setRollerVolts(9);
    tick(50);
    assertEquals(1, inputs.hopperCount);
    assertEquals(0.550198434, sim.rollerPose().getX(), 1e-8);
    assertEquals(0.063964154, sim.rollerPose().getZ(), 1e-8);
  }

  @Test
  void gatesCaptureOnDeploymentDirectionSpeedAndLocation() {
    sim.reset(List.of(new Translation2d(-0.5, 0), new Translation2d(0.5, 0.5),
        new Translation2d(0.5, 0)));
    sim.setRollerVolts(9);
    tick(40);
    assertEquals(0, inputs.hopperCount);
    sim.setDeployed(true);
    tick(10);
    assertEquals(0, inputs.hopperCount);
    tick(40);
    assertEquals(1, inputs.hopperCount);
    assertEquals(2, sim.fieldPieces().length);
    sim.setRollerVolts(-7);
    tick(30);
    assertEquals(0, inputs.hopperCount);
    assertEquals(3, sim.fieldPieces().length);
  }

  @Test
  void respectsCapacityAndClearsJamOnlyAfterSustainedReverse() {
    sim.reset(Collections.nCopies(51, new Translation2d(0.5, 0)));
    sim.injectJam();
    sim.setDeployed(true);
    sim.setRollerVolts(9);
    tick(40);
    assertTrue(inputs.jammed);
    assertEquals(0, inputs.hopperCount);
    assertEquals(0, inputs.rollerVelocityRadPerSec);
    sim.setRollerVolts(-7);
    tick(9);
    assertTrue(inputs.jammed);
    tick(1);
    assertFalse(inputs.jammed);
    sim.setRollerVolts(9);
    tick(360);
    assertTrue(inputs.full);
    assertEquals(50, inputs.hopperCount);
    assertEquals(0, inputs.rollerAppliedVolts);
    assertEquals(1, sim.fieldPieces().length);
  }
}
