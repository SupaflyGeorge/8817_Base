// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.Navigation;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.BooleanSupplier;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.MapleDriveSim;
import org.littletonrobotics.junction.Logger;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private MapleDriveSim sim;
  private final MatchPanel panel;
  private boolean autoIntake;
  private double collectUntil, nextScan;
  public void updatePanel() { panel.update(); }
  private frc.robot.subsystems.intake.SimMatch match;

  public void prepareStationAuto(Command selected) {
    if (match != null) match.beginStationAuto(selected);
  }

  public void tickMatch() {
    if (match != null) match.tick(sim.pose3d().getZ(), sim.airborne(), sim.rampForceNewtons());
  }

  private boolean driverEnabled() {
    return match == null || (DriverStation.isTeleopEnabled() && match.driver());
  }

  private boolean practiceMode() {
    return match == null || match.practice();
  }
  private frc.robot.subsystems.intake.HubAssist hubPlan;

  private final ErrorStats wheels = new ErrorStats();
  private final ErrorStats highRate = new ErrorStats();
  private final ErrorStats baseline = new ErrorStats();

  private static class ErrorStats {
    private double peak, sum;
    private long count;

    void reset() {
      peak = sum = 0;
      count = 0;
    }

    void record(String prefix, Pose2d estimate, Pose2d truth) {
      double error = estimate.getTranslation().getDistance(truth.getTranslation());
      if (edu.wpi.first.wpilibj.DriverStation.isEnabled()) {
        peak = Math.max(peak, error);
        sum += error;
        count++;
      }
      Logger.recordOutput(prefix + "PositionErrorMeters", error);
      Logger.recordOutput(prefix + "MaxPositionErrorMeters", peak);
      Logger.recordOutput(prefix + "MeanPositionErrorMeters", count == 0 ? 0 : sum / count);
      Logger.recordOutput(prefix + "HeadingErrorDegrees",
          estimate.getRotation().minus(truth.getRotation()).getDegrees());
    }
  }

  public void simulationPeriodic() {
    if (sim == null) return;
    // Compare the same tick before advancing the physics.
    Logger.recordOutput("Simulation/GroundTruth", sim.pose());
    var surface = sim.pose3d();
    Logger.recordOutput("Simulation/RampForceNewtons", sim.rampForceNewtons());
    Logger.recordOutput("Simulation/Airborne", sim.airborne());
    Logger.recordOutput("Simulation/Robot3d", surface);
    Logger.recordOutput("Simulation/OnBump", surface.getZ() > 0.001);
    Logger.recordOutput("Simulation/Baseline50Hz/Pose", sim.baselinePose());
    Logger.recordOutput("Simulation/Wheels250Hz/Pose", drive.wheelPose());
    wheels.record("Simulation/Wheels250Hz/", drive.wheelPose(), sim.pose());
    highRate.record("Simulation/", drive.getPose(), sim.pose());
    baseline.record("Simulation/Baseline50Hz/", sim.baselinePose(), sim.pose());
    Logger.recordOutput("Simulation/HeadingLockButton", controller.a().getAsBoolean());
    Logger.recordOutput("Simulation/RightStickX", controller.getRightX());
    Logger.recordOutput("Simulation/GroundTruthYawDeg", sim.pose().getRotation().getDegrees());
    Logger.recordOutput("Simulation/EstimatedYawDeg", drive.getRotation().getDegrees());
    sim.step();
  }

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));

        // The ModuleIOTalonFXS implementation provides an example implementation for
        // TalonFXS controller connected to a CANdi with a PWM encoder. The
        // implementations
        // of ModuleIOTalonFX, ModuleIOTalonFXS, and ModuleIOSpark (from the Spark
        // swerve
        // template) can be freely intermixed to support alternative hardware
        // arrangements.
        // Please see the AdvantageKit template documentation for more information:
        // https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template#custom-module-implementations
        //
        // drive =
        // new Drive(
        // new GyroIOPigeon2(),
        // new ModuleIOTalonFXS(TunerConstants.FrontLeft),
        // new ModuleIOTalonFXS(TunerConstants.FrontRight),
        // new ModuleIOTalonFXS(TunerConstants.BackLeft),
        // new ModuleIOTalonFXS(TunerConstants.BackRight));
        break;

      case SIM:
        sim = new MapleDriveSim(new Pose2d(2.0, 4.0, Rotation2d.kZero));
        drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
        drive.setPose(sim.pose());
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }

    var vision = new frc.robot.subsystems.vision.Vision(drive, sim);

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    IntakeIOSim scoring = null;
    if (sim != null) {
      var practice = new IntakeIOSim(sim::pose);
      scoring = practice;
      practice.setChassis(sim::pose3d, sim::fieldVelocity);
      practice.setRedAlliance(() -> DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
          == DriverStation.Alliance.Red);
      var intake = new Intake(practice);
      match = new frc.robot.subsystems.intake.SimMatch(
          practice, intake, drive, controller.getHID(), this::getAutonomousCommand);
      var reverse = controller.rightBumper();
      var hood = controller.leftBumper();
      intake.setDefaultCommand(Commands.runEnd(() -> {
        boolean teleop = driverEnabled();
        boolean clearing = teleop && reverse.getAsBoolean();
        boolean shoot = teleop && !clearing && controller.getRightTriggerAxis() > 0.5;
        boolean manual = hood.getAsBoolean();
        boolean red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
            == DriverStation.Alliance.Red;
        var solution = frc.robot.subsystems.intake.HubAssist.solve(
            drive.getPose(), drive.getChassisSpeeds(), red, vision.hasRecentPose());
        hubPlan = shoot && !manual ? solution : null;
        if (hubPlan != null) practice.trackHub(hubPlan);
        else practice.setScoring(shoot, teleop && manual);
        Logger.recordOutput("Simulation/HubDistanceMeters", solution.distance());
        Logger.recordOutput("Simulation/HubYawErrorDeg", Math.toDegrees(solution.errorRad()));
        Logger.recordOutput("Simulation/HubTracking", hubPlan != null && solution.valid());
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("Hub/DistanceMeters", solution.distance());
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putBoolean("Hub/VisionFresh", vision.hasRecentPose());
        double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
        if (!teleop || shoot || clearing) collectUntil = 0;
        else if (autoIntake && !intake.full() && !intake.jammed() && now >= nextScan) {
          nextScan = now + .06;
          if (MatchPanel.fuelAhead(drive.getPose(), practice.fieldPieces())) collectUntil = now + .40;
        }
        boolean automatic = autoIntake && now < collectUntil && !intake.jammed();
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putBoolean("Hub/AutoIntake", autoIntake);
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("Hub/Error", Math.toDegrees(solution.errorRad()));
        if (teleop) {
          String cue = MatchPanel.cue(clearing, intake.jammed(), intake.count(), shoot, manual,
              match.active(), vision.hasRecentPose(), solution, practice.ready());
          edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putString("Hub/Cue", cue);
          Logger.recordOutput("Simulation/DriverCue", cue);
        }
        if (clearing) intake.set(Intake.Mode.REVERSE);
        else if (teleop && !shoot && !intake.full() && (automatic || controller.getLeftTriggerAxis() > 0.5)) intake.set(Intake.Mode.COLLECT);
        else intake.set(Intake.Mode.STOW);
      }, () -> {
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putString("Hub/Cue", "Idle");
        hubPlan = null;
        practice.setScoring(false, false);
        intake.set(Intake.Mode.STOW);
      }, intake));
      controller.povLeft().and(this::driverEnabled).and(this::practiceMode)
          .onTrue(Commands.runOnce(practice::loadField, intake));
      controller.povDown().and(this::driverEnabled).and(this::practiceMode)
          .onTrue(Commands.runOnce(() -> practice.stage(sim.pose()), intake));
      controller.povUp().and(this::driverEnabled).and(this::practiceMode)
          .onTrue(Commands.runOnce(practice::injectJam, intake));
      frc.robot.commands.RefinedAuto.addChoices(autoChooser, drive, sim, intake, practice, vision);
      autoChooser.addOption("SIM - Choreo Benchmark",
          new frc.robot.commands.ChoreoBenchmark(drive, sim));
      autoChooser.addOption("SIM - Choreo Constrained",
          new frc.robot.commands.ChoreoBenchmark(drive, sim, true));
      autoChooser.addOption("SIM - Choreo Limited + FF",
          new frc.robot.commands.ChoreoBenchmark(drive, sim, true,
              frc.robot.subsystems.drive.AccelerationFeedforward.SELECTED_SCALE));
      autoChooser.addOption("SIM - Camera Benchmark",
          new frc.robot.subsystems.vision.LocalizationBenchmark(drive, sim, vision));
    }

    // Set up SysId routines
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    // Configure the button bindings
    panel = new MatchPanel(drive, vision, match, scoring, sim);
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> driverEnabled() ? -controller.getLeftY() : 0,
            () -> driverEnabled() ? -controller.getLeftX() : 0,
            () -> driverEnabled() ? -controller.getRightX() : 0, () -> driverEnabled() ? hubPlan : null));

    var headingLock = DriveCommands.joystickDriveAtAngle(
        drive, () -> -controller.getLeftY(), () -> -controller.getLeftX(), () -> Rotation2d.kZero);
    if (sim != null) {
      edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.setDefaultNumberArray(
          Navigation.OBSTACLES, new double[0]);
      controller.leftStick().and(this::driverEnabled).onTrue(
          Navigation.to(drive, Navigation.Goal.SCORE, this::overrideNavigation));
      controller.povUpRight().and(this::driverEnabled).onTrue(
          Navigation.to(drive, Navigation.Goal.TRENCH, this::overrideNavigation));
      controller.povUpLeft().and(this::driverEnabled).onTrue(
          Navigation.to(drive, Navigation.Goal.BUMP, this::overrideNavigation));
      controller.povDownRight().and(this::driverEnabled).onTrue(
          Commands.runOnce(() -> autoIntake = !autoIntake));
      controller.povRight().and(this::driverEnabled).and(this::practiceMode).whileTrue(
          Commands.runEnd(
              () -> drive.runVelocity(new edu.wpi.first.math.kinematics.ChassisSpeeds(0, 0, -1.5)),
              drive::stop, drive));
      bindApproach(controller.a(), Navigation.Goal.DEPOT, this::driverEnabled,
          headingLock.until(() -> !controller.getHID().getAButton() || !driverEnabled()));
      bindApproach(controller.x(), Navigation.Goal.SCORE, this::driverEnabled,
          Commands.runOnce(drive::stopWithX, drive));
      bindApproach(controller.y(), Navigation.Goal.TOWER, this::practiceMode, Commands.runOnce(() -> {
        drive.setPose(sim.pose());
        sim.resetBaseline();
        wheels.reset();
        highRate.reset();
        baseline.reset();
      }, drive).ignoringDisable(true));
      bindApproach(controller.b(), Navigation.Goal.OUTPOST, this::practiceMode,
          Commands.runOnce(() -> drive.setPose(
              new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)), drive).ignoringDisable(true));
      return;
    }
    controller.a().and(this::driverEnabled).whileTrue(headingLock);

    // Switch to X pattern when X button is pressed
    controller.x().and(this::driverEnabled).onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Reset gyro to 0° when B button is pressed
    controller
        .b().and(this::practiceMode)
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                    drive)
                .ignoringDisable(true));
  }

  private boolean overrideNavigation() {
    return !driverEnabled() || Navigation.manual(controller.getLeftX(), controller.getLeftY(),
        controller.getRightX(), controller.getRightTriggerAxis());
  }

  private void bindApproach(Trigger button, Navigation.Goal goal, BooleanSupplier legacyAllowed,
      Command legacy) {
    // Decide once on the face-button edge. Releasing the modifier first must not reset odometry.
    var assist = Navigation.to(drive, goal, this::overrideNavigation);
    // Dispatch on the rising edge only. A proxy can remain scheduled one tick after
    // heading lock ends and swallow a rapid second press of the same button.
    button.onTrue(Commands.runOnce(() -> {
      if (controller.getHID().getRightStickButton()) {
        if (!overrideNavigation()) CommandScheduler.getInstance().schedule(assist);
      } else if (legacyAllowed.getAsBoolean()) {
        CommandScheduler.getInstance().schedule(legacy);
      }
    }).ignoringDisable(true));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
