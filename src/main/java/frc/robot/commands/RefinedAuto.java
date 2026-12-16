package frc.robot.commands;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.HubAssist;
import frc.robot.subsystems.vision.Vision;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.drive.MapleDriveSim;
import frc.robot.subsystems.drive.SwerveLimiter;
import frc.robot.subsystems.vision.VisionConstants;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/** SIM only. Prepare rest-to-rest Choreo paths before enabling. */
public final class RefinedAuto extends Command {
  private static final String ROOT = "RefinedAuto/";
  static final double STOP_PREVIEW_SECONDS = 0.150;
  static final double HOLD = 0.40;
  record Cue(double time, String name) {}
  record Leg(String name, BenchmarkTiming timing, Pose2d[] poses, List<Cue> cues) {}

  static List<Leg> prepare(List<String> names) {
    return prepare(names, false);
  }

  static List<Leg> prepare(List<String> names, boolean authored) {
    if (names.isEmpty()) throw new IllegalArgumentException("Empty routine");
    var legs = new ArrayList<Leg>();
    Pose2d last = null;
    for (String name : names) {
      var path = Choreo.<SwerveSample>loadTrajectory(name)
          .orElseThrow(() -> new IllegalArgumentException("Missing path " + name));
      var nodes = path.samples();
      if (nodes.size() < 2 || nodes.get(0).t != 0) throw new IllegalArgumentException(name);
      for (var s : List.of(nodes.get(0), nodes.get(nodes.size() - 1))) {
        if (Math.hypot(s.vx, s.vy) > 0.001 || Math.abs(s.omega) > 0.001) {
          throw new IllegalArgumentException("Moving endpoint in " + name);
        }
      }
      var start = nodes.get(0).getPose();
      if (last != null && (start.getTranslation().getDistance(last.getTranslation()) > 0.001
          || Math.abs(start.getRotation().minus(last.getRotation()).getDegrees()) > 0.1)) {
        throw new IllegalArgumentException("Discontinuous start at " + name);
      }
      last = nodes.get(nodes.size() - 1).getPose();
      var timing = authored ? BenchmarkTiming.authored(path) : BenchmarkTiming.plan(path);
      var cues = path.events().stream()
          .map(e -> new Cue(timing.eventTime(e.timestamp), e.event))
          .sorted(Comparator.comparingDouble(Cue::time)).toList();
      legs.add(new Leg(name, timing, path.getPoses(), cues));
    }
    return List.copyOf(legs);
  }

  public static void addChoices(LoggedDashboardChooser<Command> chooser, Drive drive, MapleDriveSim sim,
      Intake intake, IntakeIOSim practice, Vision vision) {
    try {
      var all = prepare(ChoreoBenchmark.ROUTES);
      Consumer<String> event = name -> System.out.println("SIM Choreo marker " + name);
      chooser.addOption("SIM - Refined Out and Back", new RefinedAuto(drive, sim, all.subList(0, 2), event));
      chooser.addOption("SIM - Refined Full Course", new RefinedAuto(drive, sim, all, event));
      chooser.addOption("SIM - Intake Pickup", pickup(drive, sim, all, intake, practice));
      chooser.addOption("SIM - Pickup and Score", pickup(drive, sim, all, intake, practice)
          .andThen(score(drive, intake, practice, vision)));
    } catch (RuntimeException ex) {
      DriverStation.reportError("Refined autos unavailable - " + ex.getMessage(), false);
    }
    try {
      chooser.addOption("SIM - Depot Single Swipe", depot(drive, sim, intake, practice, vision).command());
    } catch (RuntimeException ex) {
      DriverStation.reportError("Depot Single Swipe unavailable - " + ex.getMessage(), false);
    }
    try {
      chooser.addOption("SIM - Depot + Neutral", new AdaptiveCycle(drive, sim, intake, practice, vision).command());
      chooser.addOption("SIM - Depot + Neutral (94% pickup)",
          new AdaptiveCycle(drive, sim, intake, practice, vision, false, .94).command());
    } catch (RuntimeException ex) {
      DriverStation.reportError("Depot + Neutral unavailable - " + ex.getMessage(), false);
    }
    try {
      chooser.addOption("SIM - Trench Double Swipe",
          new AdaptiveCycle(drive, sim, intake, practice, vision, true).command());
    } catch (RuntimeException ex) {
      DriverStation.reportError("Trench Double Swipe unavailable - " + ex.getMessage(), false);
    }
    var folder = new java.io.File(edu.wpi.first.wpilibj.Filesystem.getDeployDirectory(), "choreo");
    addAuthored(chooser, drive, sim, intake, folder, "");
    addAuthored(chooser, drive, sim, intake, new java.io.File(folder, "8817"), "8817/");
  }

  private static void addAuthored(LoggedDashboardChooser<Command> chooser, Drive drive,
      MapleDriveSim sim, Intake intake, java.io.File folder, String prefix) {
    var files = folder.listFiles(file -> file.isFile() && file.getName().startsWith("Auto")
        && file.getName().endsWith(".traj"));
    if (files == null) return;
    Arrays.sort(files);
    for (var file : files) {
      String name = file.getName().substring(0, file.getName().length() - 5);
      try {
        var legs = prepare(List.of(prefix + name), true);
        var route = new RefinedAuto(drive, sim, legs, marker -> {
          if (marker.equals("IntakeOn")) intake.set(Intake.Mode.COLLECT);
          if (marker.equals("IntakeOff")) intake.set(Intake.Mode.STOW);
        }, STOP_PREVIEW_SECONDS);
        route.addRequirements(intake);
        Command run = route.finallyDo(interrupted -> intake.set(Intake.Mode.STOW));
        chooser.addOption("SIM - " + prefix + name, run);
      } catch (RuntimeException ex) {
        DriverStation.reportError("Skipping " + name + " - " + ex.getMessage(), false);
      }
    }
  }

  record DepotRun(Command command, RefinedAuto route) {}

  static DepotRun depot(Drive drive, MapleDriveSim sim, Intake intake,
      IntakeIOSim practice, Vision vision) {
    var legs = prepare(List.of("8817/DepotCollect", "8817/DepotReturn"), true);
    var route = new RefinedAuto(drive, sim, legs, marker -> {
      if (marker.equals("IntakeOn")) intake.set(Intake.Mode.COLLECT);
      if (marker.equals("IntakeOff")) intake.set(Intake.Mode.STOW);
    }, STOP_PREVIEW_SECONDS);
    route.addRequirements(intake);
    var command = route.beforeStarting(() -> {
      intake.set(Intake.Mode.STOW);
      practice.startDepot();
    }).andThen(() -> intake.set(Intake.Mode.STOW))
        .andThen(score(drive, intake, practice, vision).until(practice::finishedFeeding))
        .withTimeout(20)
        .finallyDo(interrupted -> {
          intake.set(Intake.Mode.STOW);
          practice.setScoring(false, false);
          drive.stop();
        });
    return new DepotRun(command, route);
  }

  static Command score(Drive drive, Intake intake, IntakeIOSim practice, Vision vision) {
    return trackAndFeed(drive, intake, practice, vision).withTimeout(6);
  }

  static Command trackAndFeed(Drive drive, Intake intake, IntakeIOSim practice, Vision vision) {
    return Commands.runEnd(() -> {
      boolean red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
          == DriverStation.Alliance.Red;
      var plan = HubAssist.solve(drive.getPose(), drive.getChassisSpeeds(), red, vision.hasRecentPose());
      drive.runVelocity(new ChassisSpeeds(0, 0, plan.turnRate()));
      practice.trackHub(plan);
    }, () -> {
      practice.setScoring(false, false);
      drive.stop();
    }, drive, intake);
  }

  // The 2026 red origin is a half-turn about field center in blue coordinates.
  static Pose2d flip(Pose2d blue) {
    var field = VisionConstants.aprilTagLayout;
    return new Pose2d(field.getFieldLength() - blue.getX(), field.getFieldWidth() - blue.getY(),
        blue.getRotation().plus(Rotation2d.fromRadians(Math.PI)));
  }

  static SwerveSample flip(SwerveSample s) {
    var pose = flip(s.getPose());
    return new SwerveSample(s.t, pose.getX(), pose.getY(), pose.getRotation().getRadians(),
        -s.vx, -s.vy, s.omega, -s.ax, -s.ay, s.alpha, new double[4], new double[4]);
  }

  private final double stopPreviewSeconds;
  private final Drive drive;
  private final MapleDriveSim sim;
  private final List<Leg> legs;
  private final Consumer<String> event;
  private final Timer clock = new Timer();
  private SwerveLimiter limiter;
  private boolean red;
  private int index, nextCue, count, warmup;
  private double trackingSquares;
  private int trackingSamples;

  double trackingRms() {
    return trackingSamples == 0 ? Double.NaN : Math.sqrt(trackingSquares / trackingSamples);
  }

  RefinedAuto(Drive drive, MapleDriveSim sim, List<Leg> legs, Consumer<String> event) {
    this(drive, sim, legs, event, 0);
  }

  RefinedAuto(Drive drive, MapleDriveSim sim, List<Leg> legs, Consumer<String> event, double stopPreviewSeconds) {
    this.stopPreviewSeconds = stopPreviewSeconds;
    this.drive = drive;
    this.sim = sim;
    this.legs = List.copyOf(legs);
    this.event = event;
    addRequirements(drive);
  }

  static Command pickup(Drive drive, MapleDriveSim sim, List<Leg> all,
      Intake intake, IntakeIOSim practice) {
    var route = new RefinedAuto(drive, sim, all.subList(0, 2), name -> {
      if (name.equals("OutboundMidpoint")) intake.set(Intake.Mode.COLLECT);
    });
    route.addRequirements(intake);
    return route.beforeStarting(() -> {
      intake.set(Intake.Mode.STOW);
      boolean red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
          == DriverStation.Alliance.Red;
      var origin = all.get(0).poses()[0];
      practice.stage(red ? flip(origin) : origin);
    }).finallyDo(interrupted -> intake.set(Intake.Mode.STOW));
  }

  private boolean placeAtStart = true;

  private double holdSeconds = HOLD;

  RefinedAuto withEndHold(double seconds) {
    holdSeconds = seconds;
    return this;
  }

  RefinedAuto continueFromHere() {
    placeAtStart = false;
    return this;
  }

  double remainingMotion() {
    return warmup > 0 || isFinished() ? Double.POSITIVE_INFINITY
        : legs.get(index).timing().duration() - clock.get();
  }

  private Pose2d start() {
    var pose = legs.get(0).poses()[0];
    return red ? flip(pose) : pose;
  }

  @Override
  public void initialize() {
    red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
    index = count = nextCue = 0;
    warmup = placeAtStart ? 2 : 0;
    trackingSquares = trackingSamples = 0;
    clock.stop();
    drive.stop();
    if (placeAtStart) sim.placeForAuto(start());
    Logger.recordOutput(ROOT + "Red", red);
    Logger.recordOutput(ROOT + "Status", "Placing");
    Logger.recordOutput(ROOT + "Marker", "");
    Logger.recordOutput(ROOT + "MarkerCount", 0);
    if (!placeAtStart) {
      limiter = drive.newSimLimiter(true);
      begin();
    }
  }

  private void begin() {
    var leg = legs.get(index);
    nextCue = 0;
    Logger.recordOutput(ROOT + "Status", "Running");
    Logger.recordOutput(ROOT + "Leg", leg.name());
    Logger.recordOutput(ROOT + "LegIndex", index);
    Logger.recordOutput("Odometry/Trajectory", red
        ? Arrays.stream(leg.poses()).map(RefinedAuto::flip).toArray(Pose2d[]::new) : leg.poses());
    clock.restart();
  }

  @Override
  public void execute() {
    if (isFinished()) return;
    if (warmup > 0) {
      // Wait for periodic() to consume the new gyro samples before resetting odometry once.
      if (--warmup > 0) return;
      drive.setPose(start());
      sim.resetBaseline();
      limiter = drive.newSimLimiter(true);
      begin();
    }
    var leg = legs.get(index);
    double elapsed = clock.get();
    double sinceEnd = elapsed - leg.timing().duration();
    var s = leg.timing().sample(elapsed);
    if (red) s = flip(s);
    var pose = drive.getPose();
    // Measure the exact sample used this tick. Ground truth never enters the controller.
    if (sinceEnd <= 0) {
      double error = sim.pose().getTranslation().getDistance(s.getPose().getTranslation());
      trackingSquares += error * error;
      trackingSamples++;
      Logger.recordOutput(ROOT + "TrackingRmsMeters", trackingRms());
    }
    var request = ChoreoBenchmark.follow(pose, s);
    ChoreoBenchmark.refine(request, pose, s.getPose(), sinceEnd, s.alpha);
    // Anticipate drive lag with velocity only. Keep pose feedback and markers on authored time.
    if (stopPreviewSeconds > 0 && sinceEnd < 0) {
      // Use a shorter lead in transit, then increase it over the last 400 ms.
      // Sampling clamps at the stopped endpoint, even for very short legs.
      double blend = Math.max(0, 1 + sinceEnd / 0.40);
      double transit = Math.min(0.050, stopPreviewSeconds);
      double ahead = transit + blend * (stopPreviewSeconds - transit);
      var future = leg.timing().sample(elapsed + ahead);
      double sign = red ? -1 : 1;
      var lead = ChassisSpeeds.fromFieldRelativeSpeeds(sign * future.vx - s.vx,
          sign * future.vy - s.vy, 0, pose.getRotation());
      request.vxMetersPerSecond += lead.vxMetersPerSecond;
      request.vyMetersPerSecond += lead.vyMetersPerSecond;
    }
    drive.runPathVelocity(request, limiter);
    Logger.recordOutput("Odometry/TrajectorySetpoint", s.getPose());
    Logger.recordOutput(ROOT + "ElapsedSeconds", elapsed);
    Logger.recordOutput(ROOT + "Holding", sinceEnd >= 0);
    Logger.recordOutput(ROOT + "ErrorMeters", pose.getTranslation().getDistance(s.getPose().getTranslation()));
    Logger.recordOutput(ROOT + "YawErrorDeg", s.getPose().getRotation().minus(pose.getRotation()).getDegrees());
    while (nextCue < leg.cues().size() && leg.cues().get(nextCue).time() <= elapsed) {
      var cue = leg.cues().get(nextCue++);
      Logger.recordOutput(ROOT + "Marker", cue.name());
      Logger.recordOutput(ROOT + "MarkerCount", ++count);
      event.accept(cue.name());
    }
    if (sinceEnd >= holdSeconds && ++index < legs.size()) begin();
  }

  @Override
  public boolean isFinished() {
    return index >= legs.size();
  }

  @Override
  public void end(boolean interrupted) {
    clock.stop();
    drive.stop();
    limiter = null;
    Logger.recordOutput(ROOT + "Status", interrupted ? "Interrupted" : "Complete");
    Logger.recordOutput(ROOT + "Holding", false);
    Logger.recordOutput("Odometry/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Odometry/TrajectorySetpoint", drive.getPose());
  }
}
