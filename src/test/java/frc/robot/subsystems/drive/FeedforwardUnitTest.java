package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import org.junit.jupiter.api.Test;

class FeedforwardUnitTest {
  @Test
  void signedStepsStartAndRestartWithoutImpulse() {
    assertTrue(HAL.initialize(500, 0));
    var history = new AccelerationFeedforward.History();
    var states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = new SwerveModuleState();
      states[i].speedMetersPerSecond = -1;
    }
    assertArrayEquals(new double[4], history.next(states), 1e-9);
    states[0].speedMetersPerSecond = -1.2;
    states[1].speedMetersPerSecond = -0.8;
    assertArrayEquals(new double[] {-10, 10, 0, 0}, history.next(states), 1e-9);
    assertArrayEquals(new double[4], new AccelerationFeedforward.History().next(states), 1e-9);
    assertTrue(AccelerationFeedforward.KA > 0 && AccelerationFeedforward.KA < 1);
    assertThrows(IllegalArgumentException.class, () -> AccelerationFeedforward.checked(Double.NaN));
    assertThrows(IllegalArgumentException.class, () -> AccelerationFeedforward.checked(1.5));
  }
}
