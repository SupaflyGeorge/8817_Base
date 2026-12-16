package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import org.ironmaple.simulation.motorsims.SimulatedBattery;

/** SIM estimates, not characterized motor parameters. MapleSim owns the only battery. */
final class MechanismPower {
  // Normalized drum speed. Three motors at 30 A each during full acceleration,
  // 3 A each at speed. One full three-piece row costs 18% of nominal speed.
  private static final double SPIN_AMPS = 3 * 30;
  private static final double HOLD_AMPS = 3 * 3;
  private static final double FLOOR = 9.0;
  private static final double OHMS = .020;
  private static MechanismPower active;
  private double drum, amps, feederTime;
  private int settled;
  private double previousSpeed;
  private boolean braking;

  void connect() {
    // The library has one process-wide registry with no unregister API.
    if (active == null) SimulatedBattery.addElectricalAppliances(() -> Amps.of(active.amps));
    active = this;
  }

  double voltage() {
    return active == this ? SimulatedBattery.getBatteryVoltage().in(Volts) : 12;
  }

  double totalAmps() {
    return active == this ? SimulatedBattery.getTotalCurrentDrawn().in(Amps) : amps;
  }

  double amps() { return amps; }
  double fraction() { return drum; }
  boolean ready() { return settled >= 5 && drum >= .98 && voltage() >= FLOOR; }

  void reset() {
    previousSpeed = drum = amps = feederTime = 0;
    settled = 0;
    braking = false;
  }

  boolean step(boolean requested, boolean early, double speed, double omega,
      double rollerAmps, boolean pivotMoving) {
    double volts = voltage();
    boolean stationary = speed <= .08 && Math.abs(omega) <= .12;
    settled = stationary ? Math.min(5, settled + 1) : 0;
    if (speed < previousSpeed - .01) braking = true;
    else if (speed > previousSpeed + .01 || stationary) braking = false;
    previousSpeed = speed;
    boolean spin = requested && volts >= FLOOR && (stationary
        || (early && (braking || speed <= .30) && speed <= 1.6 && Math.abs(omega) <= 1.25));
    double base = rollerAmps + (pivotMoving ? 12 : 0) + (feederTime > 0 ? 10 : 0);
    feederTime = Math.max(0, feederTime - IntakeIOSim.DT);
    // Leave 0.35 V margin against delayed drive current. Do not credit regen.
    double budget = Math.max(0, (volts - FLOOR - .35) / OHMS - base);
    double draw = spin ? Math.min(budget, drum < 1 ? SPIN_AMPS : HOLD_AMPS) : 0;
    if (draw >= HOLD_AMPS) {
      drum = Math.min(1, drum + IntakeIOSim.DT * 4 * (volts / 12) * draw / SPIN_AMPS);
    } else {
      drum = Math.max(0, drum - IntakeIOSim.DT * 2);
    }
    amps = base + draw;
    return spin && draw >= HOLD_AMPS;
  }

  void released(int count) {
    drum = Math.max(0, drum - .06 * count);
    feederTime = .08;
  }
}
