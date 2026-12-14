package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.*;
import java.util.Collections;
import org.junit.jupiter.api.Test;

class MatchClockTest {
  @Test
  void coversBothAutoResultsAndEveryTick() {
    for (boolean redWon : new boolean[] {false, true}) {
      int auto = 0, driver = 0, red = 0, blue = 0;
      for (int tick = 0; tick < 8300; tick++) {
        var state = MatchClock.at(tick / 50.0, redWon);
        if (state.auto()) auto++;
        if (state.teleop()) driver++;
        if (state.red()) red++;
        if (state.blue()) blue++;
        assertFalse(state.teleop() && state.auto());
      }
      assertEquals(1000, auto);
      assertEquals(7000, driver);
      assertEquals(5500, blue);
      assertEquals(5500, red);
      assertEquals("Auto scoring", MatchClock.at(20, redWon).phase());
      assertEquals(140, MatchClock.at(23, redWon).remaining());
      assertEquals(redWon, MatchClock.at(30, redWon).redWarning());
      for (int n = 0; n < 4; n++) {
        double t = 33 + n * 25;
        boolean inactiveRed = (n % 2 == 0) == redWon;
        assertEquals(!inactiveRed, MatchClock.at(t, redWon).red());
        assertTrue(MatchClock.at(t + 2.99, redWon).counts(inactiveRed));
        assertFalse(MatchClock.at(t + 3, redWon).counts(inactiveRed));
      }
      assertEquals("End game", MatchClock.at(133, redWon).phase());
      assertTrue(MatchClock.at(165.99, redWon).counts(redWon));
      assertFalse(MatchClock.at(166, redWon).counts(redWon));
    }
  }

  @Test
  void inactiveFuelReturnsWithoutPoints() {
    var sim = new IntakeIOSim(() -> new Pose2d(8.44, 4.034536, Rotation2d.kZero));
    var inputs = new IntakeIO.IntakeIOInputs();
    sim.reset(Collections.nCopies(6, new Translation2d(8.94, 4.034536)));
    sim.setDeployed(true);
    sim.setRollerVolts(9);
    for (int i = 0; i < 80; i++) sim.updateInputs(inputs);
    sim.setClock(MatchClock.at(45, false));
    sim.setRollerVolts(0);
    sim.setScoring(true, false);
    for (int i = 0; i < 150; i++) sim.updateInputs(inputs);
    assertEquals(0, inputs.scored);
    assertEquals(6, inputs.inactive);
    assertEquals(0, inputs.missed);
    assertEquals(6, sim.fieldPieces().length);
    assertEquals(4, java.util.Arrays.stream(sim.fieldPieces()).mapToDouble(Pose3d::getY).distinct().count());
  }
}
