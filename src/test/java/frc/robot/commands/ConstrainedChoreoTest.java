package frc.robot.commands;

import org.junit.jupiter.api.Test;

/** Separate class so Gradle's forkEvery=1 gives each controller a fresh arena and HAL. */
class ConstrainedChoreoTest {
  @Test
  void tracksIdenticalRoutesWithGenerator() {
    ChoreoBenchmarkTest.runBenchmark(true);
  }
}
