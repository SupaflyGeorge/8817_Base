package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.Test;

class NavigationControlsTest {
  private static void tick(RobotContainer robot, XboxControllerSim controller) {
    controller.notifyNewData();
    DriverStation.refreshData();
    System.out.printf("NAV controls enabled=%s buttons=%x RT=%.2f%n",
        DriverStation.isTeleopEnabled(), DriverStation.getStickButtons(0), DriverStation.getStickAxis(0, 3));
    robot.tickMatch();
    CommandScheduler.getInstance().run();
    robot.updatePanel();
    SimHooks.stepTiming(.02);
    robot.simulationPeriodic();
    System.out.printf("NAV status=%s%n", SmartDashboard.getString("Navigation/Status", ""));
  }

  @Test
  void simBindingsRequireModifierAndYieldToDriver() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    try {
      var robot = new RobotContainer();
      var pad = new XboxControllerSim(0);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(true);
      tick(robot, pad);
      pad.setAButton(true);
      tick(robot, pad);
      assertEquals("", SmartDashboard.getString("Navigation/Status", ""));
      pad.setAButton(false);
      tick(robot, pad);
      pad.setRightStickButton(true);
      pad.setAButton(true);
      tick(robot, pad);
      assertEquals("Planning", SmartDashboard.getString("Navigation/Status", ""));
      pad.setRightStickButton(false);
      tick(robot, pad);
      assertEquals("Planning", SmartDashboard.getString("Navigation/Status", ""));
      pad.setAButton(false);
      pad.setLeftX(.6);
      tick(robot, pad);
      assertEquals("Cancelled", SmartDashboard.getString("Navigation/Status", ""));
      pad.setLeftX(0);
      pad.setRightStickButton(true);
      pad.setXButton(true);
      tick(robot, pad);
      assertEquals("Planning", SmartDashboard.getString("Navigation/Status", ""));
      pad.setRightTriggerAxis(.8);
      tick(robot, pad);
      assertEquals("Cancelled", SmartDashboard.getString("Navigation/Status", ""));
      pad.setRightStickButton(false);
      pad.setXButton(false);
      pad.setRightTriggerAxis(0);
      pad.setPOV(135);
      tick(robot, pad);
      pad.setPOV(-1);
      tick(robot, pad);
      assertTrue(SmartDashboard.getBoolean("Hub/AutoIntake", false));
      assertTrue(SmartDashboard.getBoolean("8817/FL/Drive", false));
      assertEquals("SIM", SmartDashboard.getString("8817/Source", ""));
      pad.setLeftStickButton(true);
      tick(robot, pad);
      assertEquals("Planning", SmartDashboard.getString("Navigation/Status", ""));
      pad.setLeftStickButton(false);
      pad.setRightX(.6);
      tick(robot, pad);
      assertEquals("Cancelled", SmartDashboard.getString("Navigation/Status", ""));
    } finally {
      CommandScheduler.getInstance().cancelAll();
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
