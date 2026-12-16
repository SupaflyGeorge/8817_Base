package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.*;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.intake.*;
import frc.robot.subsystems.vision.Vision;
import java.nio.file.*;
import java.util.*;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfEnvironmentVariable;

/** Five independent JVMs. Every shard compares the same five profiles on four route/alliance pairs. */
@EnabledIfEnvironmentVariable(named="AUTO_STUDY", matches="[0-4]")
class AutoStudyTest {
  @Test void measure() throws Exception {
    int scenario = Integer.parseInt(System.getenv("AUTO_STUDY"));
    String name = List.of("control","start","vision","battery","defender").get(scenario);
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    var scheduler = CommandScheduler.getInstance();
    var file = Path.of("build", "study", name + ".csv");
    Files.createDirectories(file.getParent());
    try (var out = Files.newBufferedWriter(file)) {
      out.write("scenario,route,red,scale,first,second,at20,final,shots,seconds,minV,contact,recovery,complete\n");
      var sim = new MapleDriveSim(new Pose2d());
      var drive = new Drive(sim, sim.module(0), sim.module(1), sim.module(2), sim.module(3));
      drive.periodic();
      var vision = new Vision(drive, sim);
      var io = new IntakeIOSim(sim::pose);
      io.setChassis(sim::pose3d, sim::fieldVelocity);
      var intake = new Intake(io);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setAutonomous(true);
      double[] scales = {1, .94, 1.04, .90, 1.02};
      for (int i = 0; i < 20; i++) {
        boolean red = i % 2 == 1, trench = i % 4 < 2;
        double scale = scales[(i/4 + i%4 + scenario)%5];
        var random = new Random(8817 + i%4);
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        io.setRedAlliance(() -> red);
        sim.setSupplyCap(scenario == 3 ? 9.8 : 12.0);
        var cycle = new AdaptiveCycle(drive, sim, intake, io, vision, trench, scale);
        var command = cycle.command();
        scheduler.schedule(command);
        boolean hit = false;
        int at20 = 0, step = 0;
        for (; step <= 1500 && command.isScheduled(); step++) {
          double t = .02 * step;
          if (scenario == 1 && step == 0) {
            var delta = new Transform2d(random.nextDouble(-.10,.10),random.nextDouble(-.10,.10),
                Rotation2d.fromDegrees(random.nextDouble(-4,4)));
            sim.placeForAuto(sim.pose().transformBy(delta));
          }
          vision.simulateDropout(scenario == 2 && (t >= 5.7 && t < 7.6 || t >= 15 && t < 17));
          if (scenario == 4 && !hit) {
            // A crossing opponent intercepts the return at the neutral-side edge of the bump.
            var p = red ? RefinedAuto.flip(sim.pose()) : sim.pose();
            if (p.getX() > 5.7 && p.getX() < 6.3 && sim.fieldVelocity().getX() * (red ? -1 : 1) < -1) {
              sim.contact(0, red ? -94 : 94);
              hit = true;
            }
          }
          scheduler.run();
          if (step <= 1000) at20 = io.points();
          if (!command.isScheduled()) break;
          SimHooks.stepTiming(.02);
          sim.step();
        }
        boolean done = !command.isScheduled() && cycle.neutralCount() > 0 && io.finishedFeeding();
        command.cancel();
        String row = String.format(Locale.ROOT,"%s,%s,%s,%.2f,%d,%d,%d,%d,%d,%.2f,%.3f,%s,%s,%s",
            name, trench ? "trench" : "depot", red, scale, cycle.firstPickup(), cycle.neutralCount(),
            at20, io.points(), io.shots(), step*.02, sim.cycleMinimumVolts(), hit, cycle.recovered(), done);
        out.write(row + "\n");
        out.flush();
        System.out.println("STUDY " + row);
        SimHooks.stepTiming(.02);
        sim.step();
      }
    } finally {
      scheduler.cancelAll();
      DriverStationSim.resetData();
      SimHooks.resumeTiming();
    }
  }
}
