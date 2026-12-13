package frc.robot.commands;

import org.junit.jupiter.api.Test;

class RefinedFeedforwardTest {
  @Test
  void tracksUnderReducedSteeringCap() {
    ChoreoBenchmarkTest.runBenchmark(true, frc.robot.subsystems.drive.AccelerationFeedforward.SELECTED_SCALE, "refined");
  }
}
