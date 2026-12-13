package frc.robot.commands;

import org.junit.jupiter.api.Test;

class IntakePickupBlueTest {
  @Test
  void collectsAndStowsOnInterruption() {
    RefinedAutoTest.run(false, 2, true);
  }
}
