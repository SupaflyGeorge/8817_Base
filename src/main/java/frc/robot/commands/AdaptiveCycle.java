package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.MapleDriveSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.SimMatch;
import frc.robot.subsystems.intake.HubAssist;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.vision.Vision;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/** Local SIM only. Each pickup and return is a continuous Choreo path. */
final class AdaptiveCycle {
  private final Timer timer = new Timer();
  private final Drive drive;
  private final MapleDriveSim sim;
  private final Intake intake;
  private final IntakeIOSim io;
  private final Vision vision;
  private final RefinedAuto first, secondRoute;
  private final boolean trench;
  private final double captureScale;
  int firstPickup() { return firstCount; }
  // Hub tracking continues settling with a stationary feed gate after this hold.
  private static final double SHORT_HOLD = .14;
  private final Pose2d scoringPose;
  private double departure, peakSpeed, lastProgress;
  private int lastShots;
  private final double firstDuration;
  double firstDuration() { return firstDuration; }
  private double minVolts, minAt;
  private int firstCount, secondCount, at20, firstPoints;
  private int runs, both, hit50, hit60, total, best, onTime, target;
  private String phase;
  private boolean red, recovered;

  AdaptiveCycle(Drive drive, MapleDriveSim sim, Intake intake, IntakeIOSim io, Vision vision) {
    this(drive, sim, intake, io, vision, false);
  }

  AdaptiveCycle(Drive drive, MapleDriveSim sim, Intake intake, IntakeIOSim io, Vision vision,
      boolean trench) {
    this(drive, sim, intake, io, vision, trench, 1.0);
  }

  AdaptiveCycle(Drive drive, MapleDriveSim sim, Intake intake, IntakeIOSim io, Vision vision,
      boolean trench, double captureScale) {
    this.captureScale = captureScale;
    this.trench = trench;
    this.drive = drive;
    this.sim = sim;
    this.intake = intake;
    this.io = io;
    this.vision = vision;
    var paths = RefinedAuto.prepare(trench
        ? List.of("8817/TrenchFirst", "8817/TrenchSecond")
        : List.of("8817/CycleDepot", "8817/CycleNeutral"), true);
    scoringPose = paths.get(1).poses()[0];

    var initial = retime(paths.get(0));
    firstDuration = initial.timing().duration();
    first = leg(sim, initial).withEndHold(trench ? SHORT_HOLD : .16);
    secondRoute = leg(sim, retime(paths.get(1))).withEndHold(SHORT_HOLD).continueFromHere();
  }

  private RefinedAuto.Leg retime(RefinedAuto.Leg leg) {
    double on = leg.cues().stream().filter(c -> c.name().equals("IntakeOn"))
        .mapToDouble(RefinedAuto.Cue::time).findFirst().orElse(-1);
    double off = leg.cues().stream().filter(c -> c.name().equals("IntakeOff"))
        .mapToDouble(RefinedAuto.Cue::time).findFirst().orElse(-1);
    var timing = leg.timing().fastTransit(on, off, drive.getMaxLinearSpeedMetersPerSec(), captureScale);
    var cues = leg.cues().stream().map(c -> new RefinedAuto.Cue(timing.eventTime(c.time()), c.name())).toList();
    return new RefinedAuto.Leg(leg.name(), timing, leg.poses(), cues);
  }

  private RefinedAuto leg(MapleDriveSim sim, RefinedAuto.Leg leg) {
    var route = new RefinedAuto(drive, sim, List.of(leg), marker -> {
      if (marker.equals("IntakeOn")) intake.set(Intake.Mode.COLLECT);
      if (marker.equals("IntakeOff")) intake.set(Intake.Mode.STOW);
    }, RefinedAuto.STOP_PREVIEW_SECONDS);
    route.addRequirements(intake);
    return route;
  }

  private double error() {
    var target = red ? RefinedAuto.flip(scoringPose) : scoringPose;
    return drive.getPose().getTranslation().getDistance(target.getTranslation());
  }

  boolean recovered() { return recovered; }
  int neutralCount() { return secondCount; }

  private void publish() {
    if (sim.cycleMinimumVolts() < minVolts) {
      minVolts = sim.cycleMinimumVolts();
      minAt = timer.get();
    }
    if (timer.get() <= 20) at20 = io.points();
    SmartDashboard.putNumber("Cycle/At20", at20);
    Logger.recordOutput("Cycle/At20", at20);
    peakSpeed = Math.max(peakSpeed, sim.fieldVelocity().getNorm());
    SmartDashboard.putNumber("Cycle/PeakSpeedMps", Math.round(100 * peakSpeed) / 100.0);
    Logger.recordOutput("Cycle/PeakSpeedMps", peakSpeed);
    Logger.recordOutput("Cycle/SecondStart", departure);
    Logger.recordOutput("Cycle/Overtime", Math.max(0, timer.get() - 20));
    SmartDashboard.putNumber("Cycle/Overtime", Math.max(0, timer.get() - 20));
    SmartDashboard.putNumber("Cycle/SecondStart", departure);
    Logger.recordOutput("Cycle/Phase", phase);
    Logger.recordOutput("Cycle/Remaining", Math.max(0, 20 - timer.get()));
    Logger.recordOutput("Cycle/Depot", trench ? 0 : firstCount);
    Logger.recordOutput("Cycle/FirstSwipe", firstCount);
    Logger.recordOutput("Cycle/Neutral", secondCount);
    Logger.recordOutput("Cycle/Scored", io.points());
    Logger.recordOutput("Cycle/MinimumVolts", minVolts);
    SmartDashboard.putString("Cycle/Phase", phase);
    SmartDashboard.putNumber("Cycle/Depot", trench ? 0 : firstCount);
    SmartDashboard.putNumber("Cycle/FirstSwipe", firstCount);
    SmartDashboard.putNumber("Cycle/Neutral", secondCount);
    SmartDashboard.putNumber("Cycle/Scored", io.points());
    SmartDashboard.putNumber("Cycle/Seconds", timer.get());
    SmartDashboard.putNumber("Cycle/MinimumVolts", minVolts);
  }

  private Command approach(RefinedAuto route) {
    return route.deadlineFor(Commands.run(() -> {
      if (route.remainingMotion() <= .55 && intake.count() > 0) {
        io.preSpin(HubAssist.solve(drive.getPose(), drive.getChassisSpeeds(), red, vision.hasRecentPose()));
      }
    }));
  }

  private Command unload(boolean second) {
    return Commands.runOnce(() -> {
      intake.set(Intake.Mode.STOW);
      // Leave the drum enabled through final yaw correction. Feed still requires five stable samples.
      if (second) {
        firstPoints = io.points();
        secondCount = intake.count();
      } else firstCount = Math.max(0, intake.count() - 8);
    }).andThen(Navigation.approach(drive, scoringPose, () -> false)
        .withTimeout(2.0).beforeStarting(() -> {
          io.setScoring(false, false);
          recovered = true;
          phase = "Recover";
        }).onlyIf(() -> error() > .35))
        .andThen(RefinedAuto.trackAndFeed(drive, intake, io, vision)
            // After the last release, airborne fuel follows its own trajectory.
            .until(() -> {
              if (io.shots() != lastShots) {
                lastShots = io.shots();
                lastProgress = timer.get();
              }
              return io.finishedFeeding() || (!second && intake.count() == 0)
                  || timer.get() - lastProgress >= 6;
            })
            .beforeStarting(() -> {
              lastProgress = timer.get();
              lastShots = io.shots();
              phase = second ? "Score neutral" : trench ? "Score first swipe" : "Score depot";
            })
            .onlyIf(() -> intake.count() > 0 && error() <= .55));
  }

  Command command() {
    var second = approach(secondRoute).beforeStarting(() -> {
      departure = timer.get();
      phase = trench ? "Trench second" : "Neutral";
    }).andThen(unload(true));
    return new SimMatch.FullRun(approach(first).beforeStarting(() -> {
      red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
      departure = -1;
      peakSpeed = 0;
      timer.restart();
      sim.setCycleLimit(true);
      minAt = 0;
      minVolts = io.busVolts();
      recovered = false;
      phase = trench ? "Trench first" : "Depot";
      firstCount = secondCount = firstPoints = at20 = 0;
      intake.set(Intake.Mode.STOW);
      io.startDepot();
    }).andThen(unload(false)).andThen(second)
        .deadlineFor(Commands.run(this::publish))
        .finallyDo(interrupted -> {
          timer.stop();
          sim.setCycleLimit(false);
          io.setScoring(false, false);
          intake.set(Intake.Mode.STOW);
          drive.stop();
          phase = interrupted ? "Cancelled"
              : !io.finishedFeeding() ? "Incomplete" : secondCount == 0 ? "Empty second pickup" : "Complete";
          publish();
          boolean twoScores = firstPoints > 0 && io.points() > firstPoints && io.finishedFeeding();
          if (!interrupted) {
            runs++;
            if (twoScores) both++;
            if (at20 >= 50) hit50++;
            if (at20 >= 60) hit60++;
            best = Math.max(best, at20);
            if (phase.equals("Complete") && timer.get() <= 20) {
              onTime++;
              if (at20 >= 50) target++;
            }
            total += at20;
          }
          SmartDashboard.putString("Review/Auto", trench ? "Trench Double Swipe" : captureScale == .94 ? "Depot + Neutral (94%)" : "Depot + Neutral");
          SmartDashboard.putNumber("Review/Runs", runs);
          SmartDashboard.putNumber("Review/Both", both);
          SmartDashboard.putNumber("Review/Hit50", hit50);
          SmartDashboard.putNumber("Review/Hit60", hit60);
          SmartDashboard.putNumber("Review/Best", best);
          SmartDashboard.putNumber("Review/OnTime", onTime);
          SmartDashboard.putNumber("Review/Target", target);
          SmartDashboard.putNumber("Review/Last20", at20);
          SmartDashboard.putNumber("Review/Final", io.points());
          SmartDashboard.putNumber("Review/Extra", Math.max(0, io.points() - at20));
          SmartDashboard.putNumber("Review/Duration", timer.get());
          SmartDashboard.putNumber("Review/ExtraTime", Math.max(0, timer.get() - 20));
          SmartDashboard.putBoolean("Review/Recovery", recovered);
          SmartDashboard.putNumber("Review/First", firstCount);
          SmartDashboard.putNumber("Review/Second", secondCount);
          SmartDashboard.putNumber("Review/Low", minVolts);
          SmartDashboard.putNumber("Review/Peak", peakSpeed);
          SmartDashboard.putNumber("Review/Mean", runs == 0 ? 0 : (double) total / runs);
          SmartDashboard.putString("Review/Result", phase);
          System.out.printf("FULL departure=%.2f peak=%.2f overtime=%.2f%n",
              departure, peakSpeed, Math.max(0, timer.get() - 20));
          System.out.printf("CYCLE trench=%s red=%s phase=%s first=%d neutral=%d score=%d shots=%d time=%.2f minV=%.2f at=%.2f recovery=%s%n",
              trench, red, phase, firstCount, secondCount, io.points(), io.shots(), timer.get(), minVolts, minAt, recovered);
        }));
  }
}
