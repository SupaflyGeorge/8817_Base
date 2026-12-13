package frc.robot.commands;

import frc.robot.subsystems.drive.AccelerationFeedforward;
import org.junit.jupiter.api.Test;

class FeedforwardBenchmarkTest {
  @Test
  void tracksWithAccelerationFeedforward() {
    ChoreoBenchmarkTest.runBenchmark(true, AccelerationFeedforward.SELECTED_SCALE);
  }
}
