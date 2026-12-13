package frc.robot.commands;

import org.junit.jupiter.api.Test;

class IntakePickupRedTest {
  @Test
  void collectsAndStowsOnInterruption() {
    RefinedAutoTest.run(true, 2, true);
  }
}
