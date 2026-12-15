package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class MapleDriveModelTest {
  @Test
  void buildsWideFourModuleRobotAtRequestedPose() {
    assertTrue(HAL.initialize(500, 0));
    var config = MapleDriveModel.config();
    assertEquals(57.833027175, config.robotMass.in(Kilograms), 1e-6);
    assertEquals(32.5, config.bumperLengthX.in(Inches), 1e-6);
    assertEquals(37.5, config.bumperWidthY.in(Inches), 1e-6);
    assertEquals(7.65664218, RobotPhysics.YAW_INERTIA_KG_M2, 1e-7);
    assertEquals(4, config.moduleTranslations.length);
    for (var corner : config.moduleTranslations) {
      assertEquals(0.250825, Math.abs(corner.getX()), 1e-6);
      assertEquals(0.314325, Math.abs(corner.getY()), 1e-6);
    }
    var start = new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(30));
    var model = MapleDriveModel.create(start);
    assertEquals(4, model.getModules().length);
    assertEquals(start, model.getSimulatedDriveTrainPose());
  }
}
