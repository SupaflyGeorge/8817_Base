package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.geometry.*;
import org.junit.jupiter.api.Test;

class MatchPanelTest {
  @Test void cuePrioritizesClearingAndRequiresCurrentAimAndAnActiveHub() {
    var aim = new frc.robot.subsystems.intake.HubAssist(3, 0, .7, 4, true, true);
    assertEquals("Reversing", MatchPanel.cue(true,true,0,true,false,true,true,aim,true));
    assertEquals("Jam - RB", MatchPanel.cue(false,true,0,true,false,true,true,aim,true));
    assertEquals("Collect - LT", MatchPanel.cue(false,false,0,true,false,true,true,aim,true));
    assertEquals("Hub off", MatchPanel.cue(false,false,1,true,false,false,true,aim,true));
    assertEquals("Pose stale", MatchPanel.cue(false,false,1,true,false,true,false,aim,true));
    assertEquals("Spinning up", MatchPanel.cue(false,false,1,true,false,true,true,aim,false));
    assertEquals("Ready", MatchPanel.cue(false,false,1,true,false,true,true,aim,true));
  }

  @Test void floorDetectionUsesRobotCoordinatesAndRejectsAirborneFuel() {
    var robot = new Pose2d(2, 4, Rotation2d.fromDegrees(90));
    assertTrue(MatchPanel.fuelAhead(robot, new Pose3d[]{new Pose3d(2,5,.075,new Rotation3d())}));
    assertFalse(MatchPanel.fuelAhead(robot, new Pose3d[]{new Pose3d(2,3,.075,new Rotation3d()),
        new Pose3d(2,5,.5,new Rotation3d()), new Pose3d(3,5,.075,new Rotation3d())}));
  }

  @Test void summariesDoNotCountPlacementJumpsOrLeakPreviousRuns() {
    var s = new MatchPanel.Summary();
    s.begin();
    s.sample(new Pose2d(),12,20,0,1,0);
    s.sample(new Pose2d(.12,0,new Rotation2d()),10,75,1,1,0);
    s.sample(new Pose2d(6,0,new Rotation2d()),11,35,2,3,1);
    assertEquals(.12,s.distance,1e-6);
    assertEquals(10,s.min);
    assertEquals(75,s.peak);
    assertTrue(s.report().contains("scored=2"));
    s.begin();
    assertEquals(0,s.distance);
    assertEquals(0,s.shots);
  }
}
