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
  // RefinedAuto.score continues settling with a stationary feed gate after this hold.
  private static final double SHORT_HOLD = .20;
  private final Pose2d scoringPose;
  private final double neutralSeconds;
  private double minVolts, minAt;
  private int firstCount, secondCount;
  private String phase;
  private boolean red, recovered;

  AdaptiveCycle(Drive drive, MapleDriveSim sim, Intake intake, IntakeIOSim io, Vision vision) {
    this(drive, sim, intake, io, vision, false);
  }

  AdaptiveCycle(Drive drive, MapleDriveSim sim, Intake intake, IntakeIOSim io, Vision vision,
      boolean trench) {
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
    neutralSeconds = paths.get(1).timing().duration() + SHORT_HOLD;
    first = leg(sim, paths.get(0)).withEndHold(trench ? SHORT_HOLD : RefinedAuto.HOLD);
    secondRoute = leg(sim, paths.get(1)).withEndHold(SHORT_HOLD).continueFromHere();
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

  static boolean timeForNeutral(double remaining, double travel) {
    return remaining >= travel + 2.45;
  }

  boolean recovered() { return recovered; }
  int neutralCount() { return secondCount; }

  private void publish() {
    if (sim.cycleMinimumVolts() < minVolts) {
      minVolts = sim.cycleMinimumVolts();
      minAt = timer.get();
    }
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

  private boolean canDepart() {
    return intake.count() == 0 && error() < .25
        && timeForNeutral(20 - timer.get(), neutralSeconds);
  }

  private Command unload(boolean second) {
    return Commands.runOnce(() -> {
      intake.set(Intake.Mode.STOW);
      io.setEarlySpin(false);
      if (second) secondCount = intake.count();
      else firstCount = Math.max(0, intake.count() - 8);
    }).andThen(Navigation.approach(drive, scoringPose, () -> false)
        .withTimeout(2.0).beforeStarting(() -> {
          io.setScoring(false, false);
          recovered = true;
          phase = "Recover";
        }).onlyIf(() -> error() > .35 && timer.get() < 16))
        .andThen(RefinedAuto.score(drive, intake, io, vision)
            // After the last release, airborne fuel follows its own trajectory.
            // Only leave early for a viable second swipe. Wait for the final score otherwise.
            .until(() -> io.finishedFeeding() || (trench && !second && canDepart()))
            .beforeStarting(() -> phase = second ? "Score neutral" : trench ? "Score first swipe" : "Score depot")
            .onlyIf(() -> intake.count() > 0 && error() <= .55));
  }

  Command command() {
    var second = approach(secondRoute).beforeStarting(() -> phase = trench ? "Trench second" : "Neutral")
        .andThen(unload(true))
        .onlyIf(() -> canDepart() && (trench || io.finishedFeeding()));
    return approach(first).beforeStarting(() -> {
      red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
      timer.restart();
      sim.setCycleLimit(true);
      minAt = 0;
      minVolts = io.busVolts();
      recovered = false;
      phase = trench ? "Trench first" : "Depot";
      firstCount = secondCount = 0;
      intake.set(Intake.Mode.STOW);
      io.startDepot();
    }).andThen(unload(false)).andThen(second)
        .deadlineFor(Commands.run(this::publish))
        .withTimeout(20)
        .finallyDo(interrupted -> {
          timer.stop();
          sim.setCycleLimit(false);
          io.setScoring(false, false);
          intake.set(Intake.Mode.STOW);
          drive.stop();
          phase = timer.hasElapsed(19.99) ? "Deadline" : interrupted ? "Cancelled"
              : !io.finishedFeeding() ? "Incomplete" : secondCount == 0 ? (trench ? "First only" : "Depot only") : "Complete";
          publish();
          System.out.printf("CYCLE trench=%s red=%s phase=%s first=%d neutral=%d score=%d shots=%d time=%.2f minV=%.2f at=%.2f recovery=%s%n",
              trench, red, phase, firstCount, secondCount, io.points(), io.shots(), timer.get(), minVolts, minAt, recovered);
        });
  }
}
