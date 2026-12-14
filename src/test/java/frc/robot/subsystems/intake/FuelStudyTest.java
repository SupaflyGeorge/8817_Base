package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import java.util.Collections;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
import org.junit.jupiter.api.Test;

class FuelStudyTest {
  private final IntakeIO.IntakeIOInputs inputs = new IntakeIO.IntakeIOInputs();

  private void tick(IntakeIOSim sim, int count) {
    for (int i = 0; i < count; i++) sim.updateInputs(inputs);
  }

  private IntakeIOSim loaded(Pose2d robot, int count) {
    var sim = new IntakeIOSim(() -> robot);
    var point = robot.transformBy(new Transform2d(0.5, 0, Rotation2d.kZero)).getTranslation();
    sim.reset(Collections.nCopies(count, point));
    sim.setDeployed(true);
    sim.setRollerVolts(9);
    tick(sim, 370);
    sim.setRollerVolts(0);
    assertEquals(count, inputs.hopperCount);
    return sim;
  }

  @Test
  void timesFullBurstAndCountsBothAlliances() {
    for (boolean red : new boolean[] {false, true}) {
      var robot = new Pose2d(red ? 8.10 : 8.44, 4.034536,
          Rotation2d.fromDegrees(red ? 180 : 0));
      var sim = loaded(robot, 50);
      sim.setRedAlliance(() -> red);
      sim.setScoring(true, false);
      int first = 0, last = 0;
      for (int n = 1; n <= 260; n++) {
        int before = inputs.shots;
        tick(sim, 1);
        if (inputs.shots != before) {
          if (first == 0) {
            first = n;
            var row = sim.airborne();
            assertEquals(3, row.length);
            assertEquals(0.15, Math.abs(row[0].getY() - row[1].getY()), 1e-8);
            assertEquals(0.30, Math.abs(row[0].getY() - row[2].getY()), 1e-8);
          }
          assertEquals(inputs.shots == 50 ? 2 : 3, inputs.shots - before);
          last = n;
        }
        assertEquals(50, inputs.hopperCount + inputs.shots);
        assertEquals(inputs.shots, inputs.scored + inputs.missed + sim.airborne().length);
      }
      double rate = (inputs.shots - sim.lastBatch()) / ((last - first) * 0.02);
      System.out.printf("BURST red=%s shots=%d scored=%d rate=%.3f last=%.2f%n",
          red, inputs.shots, inputs.scored, rate, last * 0.02);
      assertEquals(15.5, rate, 0.1);
      assertEquals(15, first);
      assertEquals(50, inputs.scored);
      assertEquals(100, inputs.accuracyPercent);
      assertEquals(50, sim.fieldPieces().length);
      for (var piece : sim.fieldPieces()) {
        assertTrue(red ? piece.getX() < 11.3 : piece.getX() > 5.2);
      }
    }
  }

  @Test
  void rejectsRisingAndWrongAllianceAndDoesNotBankShots() {
    var low = new Pose3d(4.5974, 4.034536, 1, new Rotation3d());
    var high = new Pose3d(4.5974, 4.034536, 2, new Rotation3d());
    assertFalse(FuelField.crossesHub(low, high, false));
    assertFalse(FuelField.crossesHub(high, low, true));
    var sim = loaded(new Pose2d(6, 2, Rotation2d.kZero), 3);
    sim.injectJam();
    sim.setScoring(true, false);
    tick(sim, 100);
    assertEquals(0, inputs.shots);
    sim.setRollerVolts(-7);
    tick(sim, 10);
    sim.setRollerVolts(0);
    tick(sim, 2);
    assertEquals(3, inputs.shots);
    assertEquals(3, sim.airborne().length);
    tick(sim, 110);
    assertEquals(3, inputs.missed);
    assertEquals(0, inputs.accuracyPercent);
    assertEquals(3, sim.fieldPieces().length);
  }

  @Test
  void readsHubAlignmentBeforeReleaseAndScoresOnceAfterDrivingAway() {
    var pose = new Pose2d[] {new Pose2d(1, 4.034536, Rotation2d.fromDegrees(180))};
    var sim = new IntakeIOSim(() -> pose[0]);
    sim.reset(Collections.nCopies(2, new Translation2d(0.5, 4.034536)));
    sim.setDeployed(true);
    sim.setRollerVolts(9);
    tick(sim, 50);
    sim.setRollerVolts(0);
    sim.setScoring(true, false);
    for (int n = 0; n < 15; n++) {
      pose[0] = new Pose2d(1 + n * 0.005, 4.034536, Rotation2d.fromDegrees(180));
      tick(sim, 1);
    }
    assertTrue(sim.aligned());
    assertEquals(2, sim.airborne().length);
    assertEquals(0, inputs.scored);
    pose[0] = new Pose2d();
    assertFalse(sim.aligned());
    tick(sim, 40);
    assertTrue(sim.justScored());
    tick(sim, 60);
    assertEquals(2, inputs.scored);
    assertEquals(0, inputs.missed);
    assertFalse(sim.justScored());
  }

  @Test
  void picksUpNativeFuelOnlyOnceAndResets() {
    assertTrue(HAL.initialize(500, 0));
    var sim = new IntakeIOSim(() -> new Pose2d(2, 4, Rotation2d.kZero));
    sim.loadField();
    var arena = SimulatedArena.getInstance();
    int initial = sim.fieldPieces().length;
    assertTrue(initial > 0);
    arena.addGamePiece(new RebuiltFuelOnField(new Translation2d(2.5, 4)));
    sim.setDeployed(true);
    sim.setRollerVolts(9);
    tick(sim, 60);
    assertEquals(1, inputs.hopperCount);
    assertEquals(initial, sim.fieldPieces().length);
    sim.stage(new Pose2d());
    tick(sim, 1);
    assertFalse(inputs.fieldMode);
    assertEquals(3, sim.fieldPieces().length);
    assertEquals(0, inputs.hopperCount);
  }
}
