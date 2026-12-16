package frc.robot;

import static edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.*;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.MapleDriveSim;
import frc.robot.subsystems.intake.*;
import frc.robot.subsystems.vision.Vision;
import java.util.ArrayList;
import org.littletonrobotics.junction.Logger;

/** Read-only diagnostics. A failed check never disables the robot. */
final class MatchPanel {
  private final Drive drive;
  private final Vision vision;
  private final SimMatch match;
  private final IntakeIOSim sim;
  private final Field2d field = new Field2d();
  private static final String[] corners = {"FL","FR","BL","BR"};
  private final Summary summary = new Summary();
  private double last, overtime, began;
  private static void number(String key, double value) {
    putNumber(key, Math.rint(value * 100) / 100);
  }
  private boolean wasAuto;
  private SimOpponent opponent;
  private final MapleDriveSim chassis;

  MatchPanel(Drive drive, Vision vision, SimMatch match, IntakeIOSim sim, MapleDriveSim chassis) {
    this.chassis = chassis;
    if (sim != null) setDefaultBoolean("Practice/Opponent", false);
    this.drive = drive;
    this.vision = vision;
    this.match = match;
    this.sim = sim;
    putData("8817/Field", field);
    putString("8817/Source", Constants.currentMode.toString());
    putBoolean("8817/MechanismsSim", sim != null);
  }

  // Practice aid using simulated floor fuel only. No real camera object detection is implied.
  static boolean fuelAhead(Pose2d pose, Pose3d[] floor) {
    for (var ball : floor) {
      if (ball.getZ() > .15) continue;
      var p = ball.toPose2d().relativeTo(pose);
      if (p.getX() > .40 && p.getX() < 1.85 && Math.abs(p.getY()) < .35) return true;
    }
    return false;
  }

  // Descriptive only. The SIM mechanism still owns all feed decisions.
  static String cue(boolean reverse, boolean jam, int count, boolean shoot, boolean manual,
      boolean active, boolean fresh, HubAssist aim, boolean ready) {
    if (reverse) return "Reversing";
    if (jam) return "Jam - RB";
    if (count <= 0) return "Collect - LT";
    if (!shoot) return active ? "Aim - RT" : "Hub off";
    if (!active) return "Hub off";
    if (manual) return "Manual";
    if (!fresh) return "Pose stale";
    if (!aim.valid()) return "Reposition";
    if (Math.abs(aim.errorRad()) >= Math.toRadians(1.8)) return "Aligning";
    if (!aim.ready()) return "Stop moving";
    return ready ? "Ready" : "Spinning up";
  }

  static final class Summary {
    boolean running;
    double min, peak, distance;
    int at20, scored, shots, inactive;
    Pose2d previous;
    void begin() {
      running = true;
      min = Double.POSITIVE_INFINITY;
      peak = distance = at20 = scored = shots = inactive = 0;
      previous = null;
    }
    void sample(Pose2d pose, double volts, double amps, int score, int fired, int lost) {
      if (!running) return;
      min = Math.min(min, volts);
      peak = Math.max(peak, amps);
      if (previous != null) {
        double step = previous.getTranslation().getDistance(pose.getTranslation());
        if (step < .5) distance += step;
      }
      previous = pose;
      scored = score;
      shots = fired;
      inactive = lost;
    }
    String report() {
      return String.format(java.util.Locale.ROOT,
          "20s=%d scored=%d attempts=%d inactive=%d distance=%.1fm low=%.2fV peak=%.1fA",
          at20, scored, shots, inactive, distance, min, peak);
    }
  }

  private void track(Pose2d pose, double volts) {
    String phase = match.phase();
    boolean auto = phase.equals("Auto");
    if (auto && !wasAuto) {
      summary.begin();
      opponent = getBoolean("Practice/Opponent", false) ? new SimOpponent() : null;
      field.getObject("Opponent").setPoses(java.util.List.of());
      number("Practice/Taken", 0);
      number("Practice/Contacts", 0);
      overtime = 0;
      began = Timer.getFPGATimestamp();
    }
    if (phase.equals("Auto overtime")) overtime = Math.max(0, Timer.getFPGATimestamp() - began - 20);
    if (opponent != null && (auto || phase.equals("Auto overtime") || match.driver() && !match.practice())) {
      boolean red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
      opponent.step(chassis, sim, Timer.getFPGATimestamp() - began, red);
      field.getObject("Opponent").setPose(opponent.pose());
      number("Practice/Taken", opponent.held());
      number("Practice/Contacts", opponent.contacts());
      Logger.recordOutput("Simulation/Opponent", opponent.pose());
    }
    boolean leavingAuto = wasAuto && !auto;
    wasAuto = auto;
    if (!summary.running) return;
    if (auto || (leavingAuto && Timer.getFPGATimestamp() - began <= 20)) summary.at20 = sim.points();
    if (!phase.equals("Practice")) {
      summary.sample(pose, volts, sim.supplyAmps(), sim.points(), sim.shots(), sim.inactiveFuel());
    }
    if (phase.equals("Final") || phase.equals("Practice")) {
      summary.running = false;
      opponent = null;
      field.getObject("Opponent").setPoses(java.util.List.of());
      String status = phase.equals("Final") ? "Final" : "Interrupted";
      putString("Review/Status", status);
      number("Review/Overtime", overtime);
      number("Review/At20", summary.at20);
      number("Review/Scored", summary.scored);
      number("Review/Shots", summary.shots);
      number("Review/Inactive", summary.inactive);
      number("Review/MinV", summary.min);
      number("Review/PeakA", summary.peak);
      number("Review/Distance", summary.distance);
      number("Review/Accuracy", summary.shots == 0 ? 0 : Math.round(100.0 * summary.scored / summary.shots));
      Logger.recordOutput("Review/Result", status + " " + summary.report());
      System.out.println("8817 " + status + " " + summary.report());
    }
  }

  void update() {
    var pose = drive.getPose();
    double volts = sim == null ? RobotController.getBatteryVoltage() : sim.busVolts();
    if (sim != null) {
      track(pose, volts);
      if (!DriverStation.isTeleopEnabled() || !match.driver()) {
        putString("Hub/Cue", DriverStation.isDisabled() ? "Disabled" : "Match control");
      }
    }
    double now = Timer.getFPGATimestamp();
    if (now - last < .095) return;
    last = now;
    field.setRobotPose(pose);
    var speed = drive.getChassisSpeeds();
    number("8817/Speed", Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond));
    number("8817/Yaw", pose.getRotation().getDegrees());
    number("8817/Voltage", volts);
    putString("8817/Alliance", DriverStation.getAlliance().map(Enum::name).orElse("Unknown"));
    putBoolean("8817/DS", DriverStation.isDSAttached());
    putBoolean("8817/Pad", DriverStation.isJoystickConnected(0));
    putBoolean("8817/FMS", DriverStation.isFMSAttached());
    putBoolean("8817/Enabled", DriverStation.isEnabled());
    putBoolean("8817/Gyro", drive.gyroOnline());
    putBoolean("8817/Brownout", RobotController.isBrownedOut());
    var can = RobotController.getCANStatus();
    number("8817/CAN", can.percentBusUtilization * 100);
    number("8817/BusOff", can.busOffCount);
    number("8817/TxFull", can.txFullCount);
    number("8817/TxErrors", can.transmitErrorCount);
    number("8817/RxErrors", can.receiveErrorCount);
    var warnings = new ArrayList<String>();
    if (!DriverStation.isDSAttached()) warnings.add("DS");
    if (!DriverStation.isJoystickConnected(0)) warnings.add("Pad");
    if (DriverStation.getAlliance().isEmpty()) warnings.add("Alliance");
    String chosen = getString("Auto Choices/selected", "");
    if (chosen.isBlank()) chosen = getString("Auto Choices/active", "");
    if (chosen.isBlank() || chosen.equalsIgnoreCase("None")) warnings.add("Select auto");
    if (chosen.contains("SysId") || chosen.contains("Characterization")) warnings.add("Test auto");
    if (!drive.gyroOnline()) warnings.add("Gyro");
    if (!Double.isFinite(volts) || volts < 10 || RobotController.isBrownedOut()) warnings.add("Battery");
    if (can.percentBusUtilization > .85 || can.busOffCount > 0 || can.txFullCount > 0
        || can.transmitErrorCount > 0 || can.receiveErrorCount > 0) warnings.add("CAN");
    for (int i = 0; i < 4; i++) {
      var h = drive.health(i);
      String key = "8817/" + corners[i] + "/";
      putBoolean(key + "Drive", h.drive());
      putBoolean(key + "Steer", h.steer());
      putBoolean(key + "Encoder", h.encoder());
      number(key + "Angle", h.angle());
      number(key + "Speed", h.speed());
      number(key + "DriveA", h.driveAmps());
      number(key + "SteerA", h.steerAmps());
      if (!h.drive() || !h.steer() || !h.encoder()) warnings.add(corners[i]);
    }
    number("8817/Cameras", vision.cameraCount());
    number("8817/AgeMs", vision.ageMs());
    putBoolean("8817/Fresh", vision.hasRecentPose());
    if (vision.cameraCount() == 0 || !vision.hasRecentPose()) warnings.add("Vision");
    for (int i = 0; i < vision.cameraCount(); i++) {
      putBoolean("8817/Camera" + i, vision.connected(i));
      number("8817/Tags" + i, vision.visibleTags(i));
      if (!vision.connected(i)) warnings.add("Cam" + i);
    }
    if (sim == null) warnings.add("No mechanism IO");
    else if (getBoolean("Hub/Jammed", false)) warnings.add("Jam");
    putBoolean("8817/Checks", warnings.isEmpty());
    putString("8817/Inspect", warnings.isEmpty() ? "Checks OK" : String.join(" / ", warnings));
    if (sim == null) {
      number("Match/Seconds", DriverStation.getMatchTime());
      putString("Match/Phase", DriverStation.isDisabled() ? "Disabled" : DriverStation.isAutonomous() ? "Auto" : "Driver");
    }
  }
}
