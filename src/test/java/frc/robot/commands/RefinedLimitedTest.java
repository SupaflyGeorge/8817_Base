package frc.robot.commands;

import org.junit.jupiter.api.Test;

class RefinedLimitedTest {
  @Test
  void tracksUnderReducedSteeringCap() {
    ChoreoBenchmarkTest.runBenchmark(true, 0, "refined");
  }
}
