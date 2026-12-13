package frc.robot.commands;

import org.junit.jupiter.api.Test;

class FastFeedforwardTest {
  @Test
  void benchmark() {
    ChoreoBenchmarkTest.runBenchmark(true, frc.robot.subsystems.drive.AccelerationFeedforward.SELECTED_SCALE, "fast");
  }
}
