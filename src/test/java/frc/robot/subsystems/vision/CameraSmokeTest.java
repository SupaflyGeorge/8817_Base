package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.Timer;
import org.junit.jupiter.api.Test;
import org.photonvision.simulation.VisionSystemSim;

class CameraSmokeTest {
  @Test
  void reconstructsPoseFromSimulatedTag() {
    assertTrue(HAL.initialize(500, 0));
    var scene = new VisionSystemSim("test8817");
    var layout = VisionConstants.aprilTagLayout;
    scene.addAprilTags(layout);
    // Face an in-field tag from two meters away with a level test camera.
    var tag = layout.getTags().stream().map(t -> t.pose)
        .filter(p -> p.getX() > 3 && p.getX() < 13 && p.getY() > 2 && p.getY() < 6)
        .findFirst().orElseThrow();
    var robot = tag.toPose2d().transformBy(new Transform2d(2, 0, Rotation2d.kPi));
    var mount = new VisionConstants.Mount("smoke8817",
        new Transform3d(0, 0, tag.getZ(), new Rotation3d()));
    var io = new VisionIOPhotonVisionSim(mount, scene);
    var inputs = new VisionIO.VisionIOInputs();
    for (int tick = 0; tick < 100; tick++) {
      scene.update(robot);
      io.updateInputs(inputs);
      for (var sample : inputs.poseObservations) {
        if (VisionFilter.accept(sample, Timer.getFPGATimestamp())
            && sample.pose().toPose2d().getTranslation().getDistance(robot.getTranslation()) < 0.3) {
          return;
        }
      }
      Timer.delay(0.02);
    }
    fail("No usable PhotonVision estimate near the simulated robot");
  }
}
