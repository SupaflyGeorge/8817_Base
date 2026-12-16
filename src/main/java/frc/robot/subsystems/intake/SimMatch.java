package frc.robot.subsystems.intake;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.subsystems.drive.Drive;
import java.util.concurrent.ThreadLocalRandom;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/** SIM practice director. Driver Station sequences and controller-only rehearsals share one clock. */
public final class SimMatch {
  /** Local practice routines that finish the entire sequence before the driver handoff. */
  public static final class FullRun extends WrapperCommand {
    public FullRun(Command command) { super(command); }
  }

  private enum Stage { LOCAL, AUTO, WAIT, TELEOP, SETTLE, FINAL }
  private Stage stage = Stage.LOCAL;
  private double edge;
  private boolean sawFinalDisable;
  private boolean overtime;
  private final IntakeIOSim sim;
  private final Intake intake;
  private final Drive drive;
  private final Supplier<Command> selection;
  private final XboxController pad;
  private Command autoCommand;
  private double start = -1, landingUntil, previousZ;
  private boolean redWon, decided, lastStart, lastBack, lifted;
  private int autoPoints;
  private boolean readyLast;
  private double readyUntil;
  public String phase() { return clock.phase(); }
  public boolean active() { return sim.hubActive(); }
  private MatchClock clock = MatchClock.at(-1, false);

  public SimMatch(IntakeIOSim sim, Intake intake, Drive drive, XboxController pad,
      Supplier<Command> selection) {
    this.sim = sim;
    this.intake = intake;
    this.drive = drive;
    this.pad = pad;
    this.selection = selection;
    SmartDashboard.setDefaultNumber("Match/OpponentAutoFuel", 0);
  }

  public boolean practice() { return start < 0; }
  public boolean driver() { return practice() || clock.teleop(); }

  private void stop() {
    if (autoCommand != null) autoCommand.cancel();
    autoCommand = null;
    drive.stop();
    intake.set(Intake.Mode.STOW);
    sim.setScoring(false, false);
  }

  private void resetMatch(double now) {
    stop();
    overtime = false;
    start = now;
    decided = false;
    autoPoints = 0;
    clock = MatchClock.at(0, false);
    sim.setClock(clock);
    sim.loadField();
    redWon = false;
    readyLast = false;
    readyUntil = 0;
  }

  // Robot.autonomousInit schedules the selected command exactly once after field reset.
  public void beginStationAuto(Command selected) {
    resetMatch(Timer.getFPGATimestamp());
    autoCommand = selected;
    stage = Stage.AUTO;
  }

  private void begin(double now) {
    resetMatch(now);
    autoCommand = selection.get();
    if (autoCommand != null) autoCommand.schedule();
  }

  private void decide() {
    autoPoints = sim.points();
    String data = DriverStation.getGameSpecificMessage();
    if ("R".equals(data) || "B".equals(data)) redWon = "R".equals(data);
    else {
      int opponent = (int) Math.max(0, SmartDashboard.getNumber("Match/OpponentAutoFuel", 0));
      boolean usRed = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
          == DriverStation.Alliance.Red;
      redWon = autoPoints == opponent ? ThreadLocalRandom.current().nextBoolean()
          : (autoPoints > opponent) == usRed;
    }
    decided = true;
  }

  private void abort() {
    stop();
    stage = Stage.LOCAL;
    overtime = false;
    start = -1;
    clock = MatchClock.at(-1, false);
  }

  // Practice has no dedicated mode bit. Observe the actual Auto -> Disabled -> Teleop
  // sequence and anchor teleop to its own enable edge, even with a short DS delay.
  private void stationTick(double now) {
    if (!DriverStation.isDSAttached() || DriverStation.isEStopped() || DriverStation.isTest()) {
      abort();
      return;
    }
    boolean teleop = DriverStation.isTeleopEnabled();
    if (stage == Stage.AUTO) {
      double elapsed = now - start;
      if (DriverStation.isAutonomousEnabled() && elapsed < 20) {
        clock = MatchClock.at(elapsed, false);
        return;
      }
      if (elapsed < 19.5) {
        abort();
        return;
      }
      stop();
      stage = Stage.WAIT;
      edge = now;
    }
    if (stage == Stage.WAIT) {
      double gap = now - edge;
      if (gap > 6) {
        abort();
        return;
      }
      if (!teleop) {
        if (gap >= 3 && !decided) decide();
        clock = gap < 3 ? MatchClock.at(20 + gap, false) : MatchClock.waiting();
        return;
      }
      if (!decided) decide();
      stage = Stage.TELEOP;
      edge = now;
    }
    if (stage == Stage.TELEOP) {
      double elapsed = now - edge;
      if (teleop && elapsed < 140) {
        clock = MatchClock.at(23 + elapsed, redWon);
        return;
      }
      if (elapsed < 139.5) {
        abort();
        return;
      }
      stop();
      sawFinalDisable = !teleop;
      stage = Stage.SETTLE;
      edge = now;
    }
    if (stage == Stage.SETTLE) {
      sawFinalDisable |= !teleop;
      clock = MatchClock.at(163 + (now - edge), redWon);
      if (clock.phase().equals("Final")) stage = Stage.FINAL;
    } else if (stage == Stage.FINAL) {
      sawFinalDisable |= !teleop;
      if (teleop && sawFinalDisable) abort(); // A later standalone Teleop enable returns to free drive.
    }
  }

  /** Run immediately before the scheduler so timing gates and scoring share the same tick. */
  public void tick(double z, boolean inAir, double force) {
    double now = Timer.getFPGATimestamp();
    boolean enabled = DriverStation.isTeleopEnabled();
    boolean startKey = pad.getStartButton();
    boolean backKey = pad.getBackButton();
    if (stage != Stage.LOCAL) {
      stationTick(now);
    } else if (!practice() && (!enabled || (backKey && !lastBack))) {
      abort();
    } else if (enabled && startKey && !lastStart && (practice() || clock.phase().equals("Final"))) {
      begin(now);
    }
    lastStart = startKey;
    lastBack = backKey;
    if (stage == Stage.LOCAL && !practice()) {
      double time = now - start;
      // Only opted-in SIM routines extend practice. Disable, Back and E-stop still win.
      if (time >= 20 && clock.auto() && autoCommand instanceof FullRun && autoCommand.isScheduled()) {
        overtime = true;
      } else if (overtime) {
        overtime = false;
        start = now - 20;
        time = 20;
      }
      if (!overtime && !decided && time >= 23) decide();
      var next = overtime ? MatchClock.overtime() : MatchClock.at(time, redWon);
      if ((clock.auto() && !next.auto()) || (clock.teleop() && !next.teleop())) stop();
      clock = next;
    }
    sim.setClock(clock);
    boolean red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
        == DriverStation.Alliance.Red;
    boolean warning = red ? clock.redWarning() : clock.blueWarning();
    boolean active = red ? clock.red() : clock.blue();
    if ((lifted && !inAir) || (previousZ > 0.002 && z <= 0.002)) landingUntil = now + 0.14;
    lifted = inAir;
    double rumble = now < landingUntil ? 1 : Math.min(0.85,
        Math.abs(z - previousZ) * 25 + Math.abs(force) / 360.0);
    previousZ = z;
    if (warning && (int) (now * 6) % 2 == 0) rumble = Math.max(rumble, 0.65);
    boolean ready = enabled && driver() && active && sim.ready() && intake.count() > 0
        && !intake.jammed() && pad.getRightTriggerAxis() > .5;
    if (ready && !readyLast && now > readyUntil + .6) readyUntil = now + .16;
    readyLast = ready;
    if (now < readyUntil && driver()) rumble = Math.max(.65, rumble);
    if (!enabled) rumble = 0;
    pad.setRumble(GenericHID.RumbleType.kBothRumble, rumble);
    SmartDashboard.putString("Match/Control", stage == Stage.LOCAL ? "Local" : "Driver Station");
    SmartDashboard.putString("Match/Phase", clock.phase());
    SmartDashboard.putNumber("Match/Seconds", Math.ceil(clock.remaining()));
    SmartDashboard.putNumber("Match/NextChange", Math.ceil(clock.next()));
    SmartDashboard.putBoolean("Match/OurHubActive", active);
    SmartDashboard.putBoolean("Match/Warning", warning);
    SmartDashboard.putBoolean("Match/Grace", !active && clock.counts(red));
    SmartDashboard.putNumber("Match/InactiveFuel", sim.inactiveFuel());
    SmartDashboard.putNumber("Match/AutoPoints", autoPoints);
    SmartDashboard.putString("Match/AutoWinner", !decided || practice() ? "Pending" : redWon ? "Red" : "Blue");
    Logger.recordOutput("Match/Phase", clock.phase());
    Logger.recordOutput("Match/Seconds", clock.remaining());
    Logger.recordOutput("Match/NextChange", clock.next());
    Logger.recordOutput("Match/Active", active);
    Logger.recordOutput("Match/Warning", warning);
    Logger.recordOutput("Match/Rumble", rumble);
    lights(false, clock.blue(), clock.blueWarning(), now);
    lights(true, clock.red(), clock.redWarning(), now);
  }

  private void lights(boolean red, boolean active, boolean warning, double now) {
    String name = "Match/" + (red ? "Red" : "Blue");
    boolean pulse = warning && (int) (now * 6) % 2 == 0;
    Logger.recordOutput(name + "Ring", active && !pulse ? ring(red, 0, 6) : new Pose3d[0]);
    boolean chase = clock.phase().equals("Transition") && red == redWon;
    Logger.recordOutput(name + "Chase", chase ? ring(red, (int) (now * 8) % 6, 1) : new Pose3d[0]);
  }

  static Pose3d[] ring(boolean red, int first, int sides) {
    var center = FuelField.center(red);
    var line = new Pose3d[sides + 1];
    for (int i = 0; i <= sides; i++) {
      double a = (first + i + 0.5) * Math.PI / 3;
      line[i] = new Pose3d(center.getX() + 0.64 * Math.cos(a),
          center.getY() + 0.64 * Math.sin(a), FuelField.RIM + 0.07, new Rotation3d());
    }
    return line;
  }
}
