package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.*;
import frc.robot.subsystems.drive.RobotPhysics;
import frc.robot.subsystems.drive.BumpSurface;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/** Practice or MapleSim field pieces. All dimensions and response times are provisional SIM estimates. */
public final class IntakeIOSim implements IntakeIO {
  static final int CAPACITY = 50;
  static final double FEED_PER_SECOND = 15.5;
  private final FuelField field = new FuelField();
  // Provisional three-wide drum. The throughput is shared across all lanes.
  static final int LANES = 3;
  private int shots, scored, missed;
  private int lastBatch;
  private MatchClock clock = MatchClock.at(-1, false);
  private int inactive, exit;
  private final List<HubReturn> returns = new ArrayList<>();

  public void setClock(MatchClock state) { clock = state; }
  public boolean hubActive() { return field.red() ? clock.red() : clock.blue(); }
  boolean takeOpponentFuel(Pose2d opponent) {
    return field.active() && field.collect(opponent, pieces) != null;
  }

  public int points() { return scored; }
  public int inactiveFuel() { return inactive; }

  // Four exits facing the neutral zone. Stagger successive rows and spread landing locations.
  private static final class HubReturn {
    final boolean red;
    final int port;
    final double travel;
    double age;

    HubReturn(boolean red, int sequence) {
      this.red = red;
      port = sequence % 4;
      travel = 0.95 + 0.17 * ((sequence / 4) % 9);
    }

    Pose3d pose() {
      var center = FuelField.center(red);
      double u = Math.min(1, Math.max(0, (age - 0.32) / 0.68));
      double sign = red ? -1 : 1;
      double y = (port - 1.5) * 0.29845;
      if (age < 0.32) {
        double t = age / 0.32;
        return new Pose3d(center.getX() + sign * 0.65 * t, center.getY() + y * t,
            FuelField.RIM + (0.33 - FuelField.RIM) * t, new Rotation3d());
      }
      return new Pose3d(center.getX() + sign * (0.65 + travel * u),
          center.getY() + y * (1 + u), 0.33 - 0.255 * u + 0.74 * u * (1 - u), new Rotation3d());
    }
  }
  private double flash;
  private final List<FuelField.Bounce> bounces = new ArrayList<>();
  static final double DT = 0.020;
  static final double FRONT = RobotPhysics.LENGTH_X_METERS / 2;
  // A fuel center can reach one radius beyond the deployed two-inch roller.
  static final double MOUTH_END = RobotVisual.outerRoller(Math.PI / 2, 0).getX() + 0.0254 + 0.075;
  private final Supplier<Pose2d> pose;
  private final List<Translation2d> pieces = new ArrayList<>();
  // Animate only the display. The existing inventory and capture timing remain authoritative.
  private final Translation2d[] capturedAt = new Translation2d[CAPACITY];
  private final double[] progress = new double[CAPACITY];
  private double rollerRad;
  private final RobotVisual visual = new RobotVisual();

  private final List<FuelFlight> flights = new ArrayList<>();
  private boolean scoring;
  private boolean earlySpin, spinOnly;
  private Rotation2d previousYaw;
  private final MechanismPower power = new MechanismPower();

  public void connectPower() { power.connect(); }
  public double busVolts() { return power.voltage(); }
  public double supplyAmps() { return power.totalAmps(); }
  public double mechanismAmps() { return power.amps(); }
  public double drumFraction() { return power.fraction(); }
  public int shots() { return shots; }

  public void setEarlySpin(boolean enabled) { earlySpin = enabled; }
  private HubAssist assist;
  private Supplier<Pose3d> body;
  private Supplier<Translation2d> velocity = Translation2d::new;


  public void setChassis(Supplier<Pose3d> body, Supplier<Translation2d> velocity) {
    this.body = body;
    this.velocity = velocity;
  }

  public void preSpin(HubAssist solution) {
    trackHub(solution);
    spinOnly = true;
    earlySpin = true;
  }

  public void trackHub(HubAssist solution) {
    spinOnly = false;
    assist = solution;
    scoring = solution.valid();
    if (scoring) visual.track(solution);
    else visual.preview(false, false);
  }

  public boolean ready() {
    return power.ready() && assist != null && assist.ready() && spinTime >= 0.30
        && Math.abs(visual.speed() - assist.speedMps()) < 0.10
        && Math.abs(visual.hoodFraction() - assist.hoodFraction()) < 0.025;
  }

  public double simulatedSpeed() { return visual.speed(); }
  public double hoodDegrees() { return 24 * visual.hoodFraction(); }
  private double spinTime, feedDelay;

  public void setScoring(boolean spin, boolean raiseHood) {
    spinOnly = earlySpin = false;
    assist = null;
    scoring = spin;
    visual.preview(spin, raiseHood);
  }

  public Pose3d[] components() {
    return visual.poses(angle, rollerRad);
  }
  private int held;
  private boolean deployed, jammed;
  private double angle, speed, volts, reverseTime, cooldown;

  public IntakeIOSim(Supplier<Pose2d> pose) {
    this.pose = pose;
    body = () -> BumpSurface.pose(pose.get());
    stage(pose.get());
  }

  public void stage(Pose2d start) {
    var staged = new ArrayList<Translation2d>();
    for (double y : new double[] {0, -0.20, 0.20}) {
      staged.add(start.getTranslation().plus(new Translation2d(1.75, y).rotateBy(start.getRotation())));
    }
    if (clock.auto() && field.active()) {
      for (var piece : staged) field.drop(piece, pieces);
    } else reset(staged);
  }

  void reset(List<Translation2d> staged) {
    field.clear();
    bounces.clear();
    shots = scored = missed = lastBatch = 0;
    flash = 0;
    pieces.clear();
    pieces.addAll(staged);
    held = 0;
    jammed = deployed = false;
    flights.clear();
    returns.clear();
    exit = inactive = 0;
    spinOnly = earlySpin = false;
    assist = null;
    scoring = false;
    spinTime = feedDelay = 0;
    visual.reset();
    previousYaw = null;
    power.reset();
    rollerRad = 0;
    angle = speed = volts = reverseTime = cooldown = 0;
  }

  /** Explicit field mode keeps the three-piece autonomous fixture independent. */
  public void loadField() {
    reset(List.of());
    field.load();
  }

  /** SimMatch already reset the field on Start. Standalone auto needs the same field. */
  public void startDepot() {
    if (!clock.auto() || !field.active()) loadField();
    held = 8;
    for (int i = 0; i < held; ++i) {
      capturedAt[i] = new Translation2d();
      progress[i] = 1;
    }
  }

  public boolean finishedFeeding() {
    return held == 0 && flights.isEmpty();
  }

  public void setRedAlliance(java.util.function.BooleanSupplier red) {
    field.red = red;
  }

  public void injectJam() {
    jammed = true;
    reverseTime = 0;
  }

  @Override
  public void setDeployed(boolean deployed) {
    this.deployed = deployed;
  }

  @Override
  public void setRollerVolts(double volts) {
    this.volts = MathUtil.clamp(volts, -12, 12);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    var robot = pose.get();
    bounces.removeIf(b -> b.step(field, pieces));
    double delta = MathUtil.clamp((deployed ? Math.PI / 2 : 0) - angle, -6 * DT, 6 * DT);
    angle += delta;
    boolean ready = angle >= Math.toRadians(85);
    double applied = ready && !(held == CAPACITY && volts > 0) ? volts : 0;
    cooldown = Math.max(0, cooldown - DT);
    reverseTime = applied < -2 ? reverseTime + DT : 0;
    if (jammed && reverseTime >= 0.20 - 1e-9) {
      jammed = false;
      cooldown = 0.16;
    }
    double target = jammed ? 0 : applied * 12;
    speed += (target - speed) * (1 - Math.exp(-DT / 0.06));
    inputs.rollerCurrentAmps = Math.min(40, Math.abs(applied - speed / 12) * 4 + Math.abs(speed) * 0.03);
    double omega = previousYaw == null ? 0 : robot.getRotation().minus(previousYaw).getRadians() / DT;
    previousYaw = robot.getRotation();
    boolean powered = power.step(scoring, earlySpin, velocity.get().getNorm(), omega,
        inputs.rollerCurrentAmps * Math.min(1, Math.abs(applied) / power.voltage()), Math.abs(delta) > 0);
    visual.step(power.fraction());
    rollerRad = Math.IEEEremainder(rollerRad + speed * DT, 2 * Math.PI);
    for (int n = 0; n < held; n++) progress[n] = Math.min(1, progress[n] + DT / 0.30);
    if (!jammed && cooldown <= 0) {
      if (applied > 0 && speed > 45 && held < CAPACITY) {
        var local = field.collect(robot, pieces);
        if (local != null) {
          capturedAt[held] = local;
          progress[held++] = 0;
          cooldown = 0.10;
        }
      } else if (applied < 0 && speed < -40 && held > 0) {
        held--;
        var offset = new Translation2d(MOUTH_END + 0.20, (held % 3 - 1) * 0.20);
        field.drop(robot.getTranslation().plus(offset.rotateBy(robot.getRotation())), pieces);
        cooldown = 0.16;
      }
    }
    flash = Math.max(0, flash - DT);
    returns.removeIf(piece -> {
      piece.age += DT;
      if (piece.age < 1) return false;
      field.drop(piece.pose().toPose2d().getTranslation(), pieces);
      return true;
    });
    flights.removeIf(flight -> {
      var before = flight.at(flight.elapsed / flight.duration);
      flight.elapsed = Math.min(flight.duration, flight.elapsed + DT);
      var after = flight.at(flight.elapsed / flight.duration);
      if (FuelField.crossesHub(before, after, flight.red)) {
        returns.add(new HubReturn(flight.red, exit++));
        if (clock.counts(flight.red)) {
          scored++;
          flash = 0.25;
        } else inactive++;
        return true;
      }
      if (flight.elapsed < flight.duration) return false;
      missed++;
      bounces.add(new FuelField.Bounce(after.toPose2d().getTranslation(), flight.origin.getRotation()));
      return true;
    });
    spinTime = powered ? spinTime + DT : 0;
    feedDelay -= DT;
    boolean feeding = !spinOnly && powered && power.ready() && (assist == null || ready()) && spinTime >= 0.30 - 1e-9 && !jammed && volts >= 0 && held > 0
        && progress[0] >= 1;
    if (!feeding) {
      // Don't accumulate credit during idle, empty or jammed ticks.
      feedDelay = Math.max(0, feedDelay);
    } else if (feedDelay <= 1e-9) {
      int batch = 1;
      while (batch < LANES && batch < held && progress[batch] >= 1) batch++;
      held -= batch;
      System.arraycopy(capturedAt, batch, capturedAt, 0, held);
      System.arraycopy(progress, batch, progress, 0, held);
      var release = body.get();
      boolean red = field.red();
      for (int lane = 0; lane < batch; lane++) {
        double offset = (lane - (batch - 1) / 2.0) * 0.15;
        flights.add(flight(release, red, offset));
      }
      power.released(batch);
      shots += batch;
      lastBatch = batch;
      feedDelay += batch / FEED_PER_SECOND;
    }
    inputs.pivotPositionRad = angle;
    inputs.pivotVelocityRadPerSec = delta / DT;
    inputs.rollerVelocityRadPerSec = speed;
    inputs.rollerAppliedVolts = applied;
    inputs.shots = shots;
    inputs.scored = scored;
    inputs.missed = missed;
    inputs.inactive = inactive;
    inputs.accuracyPercent = scored + missed + inactive == 0 ? 0 : 100.0 * (scored + inactive) / (scored + missed + inactive);
    inputs.fieldMode = field.active();
    inputs.hopperCount = held;
    inputs.full = held == CAPACITY;
    inputs.jammed = jammed;
  }

  private FuelFlight flight(Pose3d release, boolean red, double offset) {
    return new FuelFlight(release, visual.hoodFraction(), red, offset,
        assist == null ? -1 : visual.speed(), velocity.get());
  }

  /** Visual practice arc only. Freeze field position and heading at release. */
  private static final class FuelFlight {
    final Pose2d origin;
    final Pose3d release;
    final double offset;
    final Translation2d drift;
    final double duration, height, distance;
    double elapsed;

    final boolean red;

    FuelFlight(Pose3d release, double hood, boolean red, double offset, double speed, Translation2d drift) {
      this.drift = drift;
      this.red = red;
      this.origin = release.toPose2d();
      this.release = release;
      this.offset = offset;
      if (speed < 0) {
        duration = 0.92 + 0.12 * hood;
        height = 2.45 + 0.68 * hood;
        distance = 4.2 - 0.8 * hood;
      } else {
        // The SIM arc descends through rim height at the time set by the current hood.
        double u = 0.80;
        duration = HubAssist.travelTime(hood) / u;
        height = (FuelField.RIM - 0.54 * (1 - u) - 0.075 * u) / (4 * u * (1 - u));
        distance = speed * duration;
      }
    }

    Pose3d at(double t) {
      // The drum is at the back. Negative robot X follows the driver's aim on either alliance.
      double z = 0.54 * (1 - t) + 0.075 * t + 4 * height * t * (1 - t);
      var start = release.transformBy(new Transform3d(-0.245, offset, 0.54, new Rotation3d()));
      var travel = new Translation2d(-distance * t, 0).rotateBy(origin.getRotation())
          .plus(drift.times(t * duration));
      return new Pose3d(start.getX() + travel.getX(), start.getY() + travel.getY(),
          z + (start.getZ() - 0.54) * (1 - t), start.getRotation());
    }
  }

  public int lastBatch() { return lastBatch; }

  public boolean justScored() { return flash > 0; }

  /** Predict the middle lane with the same frozen heading and arc used by an actual release. */
  public boolean aligned() {
    var shot = flight(body.get(), field.red(), 0);
    double lo = 0.5, hi = 1;
    for (int i = 0; i < 16; i++) {
      double mid = (lo + hi) / 2;
      if (shot.at(mid).getZ() > FuelField.RIM) lo = mid;
      else hi = mid;
    }
    var p = shot.at(hi);
    return FuelField.inside(p.getX(), p.getY(), shot.red);
  }

  public Pose3d[] airborne() {
    return flights.stream().map(f -> f.at(f.elapsed / f.duration)).toArray(Pose3d[]::new);
  }

  public Pose3d[] fieldPieces() {
    var floor = field.poses(pieces, bounces);
    if (returns.isEmpty()) return floor;
    var all = java.util.Arrays.copyOf(floor, floor.length + returns.size());
    for (int n = 0; n < returns.size(); n++) all[floor.length + n] = returns.get(n).pose();
    return all;
  }

  double rollerRad() {
    return rollerRad;
  }

  public Pose3d[] hopperPieces() {
    var robot = body.get();
    var visible = new Pose3d[held];
    for (int n = 0; n < held; n++) {
      double t = progress[n];
      double blend = t * t * (3 - 2 * t);
      // Display proxy with 5 x 5 slots in each of two layers.
      double x = 0.10 + new double[] {0, -0.11, 0.11, -0.22, -0.33}[n / 5 % 5];
      double y = new double[] {0, -0.12, 0.12, -0.24, 0.24}[n % 5];
      var point = capturedAt[n].interpolate(new Translation2d(x, y), blend);
      double z = 0.075 + (0.34 + 0.13 * (n / 25)) * blend + 0.21 * Math.sin(Math.PI * t);
      visible[n] = robot.transformBy(new Transform3d(point.getX(), point.getY(), z, new Rotation3d()));
    }
    return visible;
  }

  public Pose3d rollerPose() {
    var local = RobotVisual.outerRoller(angle, rollerRad);
    return body.get().transformBy(new Transform3d(local.getTranslation(), local.getRotation()));
  }
}
