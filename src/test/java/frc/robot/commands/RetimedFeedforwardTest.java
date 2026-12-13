package frc.robot.commands;

import org.junit.jupiter.api.Test;

class RetimedFeedforwardTest {
  @Test
  void benchmark() {
    ChoreoBenchmarkTest.runBenchmark(true, frc.robot.subsystems.drive.AccelerationFeedforward.SELECTED_SCALE, "retimed");
  }
}
