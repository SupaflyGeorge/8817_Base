package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import org.junit.jupiter.api.Test;

class VisionFilterTest {
  private PoseObservation frame(double t, double x, double ambiguity, int tags, double distance) {
    return new PoseObservation(t, new Pose3d(x, 2, 0, new Rotation3d()), ambiguity, tags, distance,
        PoseObservationType.PHOTONVISION);
  }

  @Test
  void rejectsBadFramesAndWeightsDistanceAndTagCount() {
    var good = frame(9.96, 2, 0.1, 1, 3);
    assertTrue(VisionFilter.accept(good, 10));
    assertFalse(VisionFilter.accept(good, 11));
    assertFalse(VisionFilter.accept(good, 9));
    assertFalse(VisionFilter.accept(frame(9.96, -1, 0, 2, 3), 10));
    assertFalse(VisionFilter.accept(frame(9.96, Double.NaN, 0, 2, 3), 10));
    assertFalse(VisionFilter.accept(frame(9.96, 2, 0.5, 1, 3), 10));
    assertFalse(VisionFilter.accept(frame(9.96, 2, 0.1, 1, 5), 10));
    var multi = frame(9.96, 2, 0, 2, 3);
    assertTrue(VisionFilter.accept(multi, 10));
    assertTrue(VisionFilter.scale(multi) < VisionFilter.scale(good));
  }
}
