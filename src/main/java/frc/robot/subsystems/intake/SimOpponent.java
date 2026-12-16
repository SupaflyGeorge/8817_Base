package frc.robot.subsystems.intake;

import edu.wpi.first.math.geometry.*;
import frc.robot.subsystems.drive.MapleDriveSim;

/** One scripted practice opponent. A moving disc, simplified contact and an independent hopper. */
public final class SimOpponent {
  private double lastPickup = -1, lastHit = -1;
  private int held, contacts;
  private Pose2d pose;

  public int held() { return held; }
  public int contacts() { return contacts; }
  public Pose2d pose() { return pose; }

  public void step(MapleDriveSim sim, IntakeIOSim field, double seconds, boolean red) {
    // Sweep north and back at 1.2 m/s. Cap captures at the same rate as 8817.
    double t = seconds % 10;
    double y = t <= 5 ? 1.05 + 1.20*t : 7.05 - 1.20*(t-5);
    double x = 7.93 + .55 * (1 - Math.cos(seconds * Math.PI / 5));
    double direction = (t <= 5 ? 1 : -1) * (red ? -1 : 1);
    pose = new Pose2d(red ? 16.54105-x : x, red ? 8.06926-y : y,
        Rotation2d.fromDegrees(90 * direction));
    if (held < 50 && seconds - lastPickup >= .1 - 1e-8 && field.takeOpponentFuel(pose)) {
      lastPickup = seconds;
      held++;
    }
    var delta = sim.pose().getTranslation().minus(pose.getTranslation());
    double distance = delta.getNorm();
    if (distance < .92 && seconds - lastHit > .55) {
      var normal = distance > .01 ? delta.div(distance) : new Translation2d(0,direction);
      var relative = new Translation2d(0,1.2*direction).minus(sim.fieldVelocity());
      double closing = relative.getX()*normal.getX() + relative.getY()*normal.getY();
      if (closing > 0) {
        double impulse = Math.min(94, 32*closing);
        sim.contact(impulse*normal.getX(), impulse*normal.getY());
        lastHit = seconds;
        contacts++;
      }
    }
  }
}
