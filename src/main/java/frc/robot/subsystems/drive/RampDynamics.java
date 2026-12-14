package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.*;
import org.dyn4j.geometry.Vector2;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;

/** Ground contact approximation on top of MapleSim's horizontal rigid body. */
final class RampDynamics {
  private static final double DT = 0.001;
  private static final double G = 9.80665;
  private final Translation2d[] wheels = Drive.getModuleTranslations();
  private double z, vz;
  double forceX;
  boolean airborne;

  void reset(Pose2d pose) {
    z = BumpSurface.pose(pose).getZ();
    vz = forceX = 0;
    airborne = false;
  }

  void step(SwerveDriveSimulation body, double mass) {
    var pose = body.getSimulatedDriveTrainPose();
    double x = pose.getX();
    forceX = 0;
    if (Math.min(Math.abs(x - BumpSurface.BLUE_X), Math.abs(x - BumpSurface.RED_X)) > 1.05
        && z == 0) return;
    double floor = BumpSurface.pose(pose).getZ();
    vz -= G * DT;
    double predicted = z + vz * DT;
    boolean airborneLastTick = airborne;
    airborne = (airborne || vz > 0.05) && predicted > floor + 0.00001;
    if (airborne) {
      // No wheel traction during flight. Preserve existing momentum and world collisions.
      body.clearAccumulatedForce();
      body.clearAccumulatedTorque();
      z = predicted;
      return;
    }
    // A wheel entering from the side must not create an unbounded vertical impulse.
    double limit = 0.30 * (body.getLinearVelocity().getMagnitude()
        + 0.41 * Math.abs(body.getAngularVelocity()));
    // Dissipate some horizontal motion at touchdown, scaled by the vertical impact.
    if (airborneLastTick && vz < -0.25) {
      double loss = Math.min(0.18, -vz * 0.045);
      body.setLinearVelocity(body.getLinearVelocity().product(1 - loss));
    }
    vz = airborneLastTick ? 0 : Math.min(limit, (floor - z) / DT);
    z = floor;
    for (var wheel : wheels) {
      var point = pose.getTranslation().plus(wheel.rotateBy(pose.getRotation()));
      if (BumpSurface.height(point) <= 0) continue;
      double grade = (BumpSurface.height(new Translation2d(point.getX() + 0.005, point.getY()))
          - BumpSurface.height(new Translation2d(point.getX() - 0.005, point.getY()))) / 0.010;
      // Project gravity down the ramp. Small rolling loss opposes the wheel's field X motion.
      double speed = body.getLinearVelocity().x
          - body.getAngularVelocity() * (point.getY() - pose.getY());
      double load = mass * G / wheels.length;
      double fx = -load * (grade / (1 + grade * grade) + 0.105 * Math.tanh(speed / 0.15));
      body.applyForce(new Vector2(fx, 0), new Vector2(point.getX(), point.getY()));
      forceX += fx;
    }
  }

  Pose3d pose(Pose2d pose) {
    var surface = BumpSurface.pose(pose);
    return new Pose3d(pose.getX(), pose.getY(), Math.max(z, surface.getZ()), surface.getRotation());
  }
}
