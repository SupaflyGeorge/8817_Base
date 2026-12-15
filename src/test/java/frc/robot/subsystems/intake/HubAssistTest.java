package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Collections;
import org.junit.jupiter.api.Test;

class HubAssistTest {
  @Test
  void noFeedOnStaleVisionBumpsOrWrongHeading() {
    var v = new ChassisSpeeds();
    assertFalse(HubAssist.solve(new Pose2d(2, 4, Rotation2d.kPi), v, false, false).valid());
    assertFalse(HubAssist.solve(new Pose2d(4.6, 2, Rotation2d.kPi), v, false, true).valid());
    var wrong = HubAssist.solve(new Pose2d(2, 4, Rotation2d.kZero), v, false, true);
    assertFalse(wrong.ready());
    assertEquals(3.5, Math.abs(wrong.turnRate()), 1e-6);
  }

  @Test
  void blocksMovingFeedThenScoresThreeWideAcrossRanges() {
    int rows = 0;
    for (boolean red : new boolean[] {false, true}) {
      for (double range : new double[] {1.6, 2.5, 3.5, 5.5}) {
        for (double lateral : new double[] {-1, 0, 1}) {
          var center = FuelField.center(red);
          var xy = center.plus(new Translation2d((red ? -1 : 1) * range, 0));
          var speed = new Translation2d(0, lateral);
          var pose = new Pose2d[] {new Pose2d(xy, Rotation2d.kZero)};
          var sim = new IntakeIOSim(() -> pose[0]);
          sim.setChassis(() -> new Pose3d(pose[0]), () -> speed);
          sim.setRedAlliance(() -> red);
          sim.reset(Collections.nCopies(3, xy.plus(new Translation2d(0.5, 0))));
          var inputs = new IntakeIO.IntakeIOInputs();
          sim.setDeployed(true);
          sim.setRollerVolts(9);
          for (int n = 0; n < 60; n++) sim.updateInputs(inputs);
          sim.setRollerVolts(0);
          var plan = HubAssist.solve(pose[0], new ChassisSpeeds(0, lateral, 0), red, true);
          pose[0] = new Pose2d(xy, Rotation2d.fromRadians(plan.errorRad()));
          var measured = ChassisSpeeds.fromFieldRelativeSpeeds(0, lateral, 0, pose[0].getRotation());
          sim.trackHub(HubAssist.solve(pose[0], measured, red, false));
          for (int n = 0; n < 25; n++) sim.updateInputs(inputs);
          assertEquals(0, inputs.shots);
          sim.trackHub(HubAssist.solve(pose[0], measured, red, true));
          for (int n = 0; n < 95; n++) sim.updateInputs(inputs);
          if (lateral != 0) {
            assertEquals(0, inputs.shots);
            assertEquals(0, sim.drumFraction());
            sim.setChassis(() -> new Pose3d(pose[0]), Translation2d::new);
            pose[0] = new Pose2d(xy, red ? Rotation2d.kPi : Rotation2d.kZero);
            sim.trackHub(HubAssist.solve(pose[0], new ChassisSpeeds(), red, true));
            for (int n = 0; n < 95; n++) sim.updateInputs(inputs);
          }
          assertEquals(3, inputs.scored, "range=" + range + " lateral=" + lateral);
          rows++;
        }
      }
    }
    System.out.println("HUB rows=" + rows + " scored=" + rows * 3);
  }
}
