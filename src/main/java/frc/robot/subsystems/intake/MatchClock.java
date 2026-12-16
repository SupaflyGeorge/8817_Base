package frc.robot.subsystems.intake;

/** Local REBUILT timeline in seconds. Both 3 s windows count in-flight fuel only. */
public record MatchClock(String phase, double remaining, double next, boolean auto,
    boolean teleop, boolean blue, boolean red, boolean blueGrace, boolean redGrace,
    boolean blueWarning, boolean redWarning) {
  static MatchClock waiting() {
    return new MatchClock("Waiting for teleop", 0, 0, false, false,
        false, false, false, false, false, false);
  }

  static MatchClock overtime() {
    return both("Auto overtime", 0, true, false);
  }

  static MatchClock at(double t, boolean redWon) {
    if (t < 0) return both("Practice", 0, false, true);
    if (t < 20) return both("Auto", 20 - t, true, false);
    if (t < 23) return pause("Auto scoring", 23 - t);
    if (t >= 166) return new MatchClock("Final", 0, 0, false, false,
        false, false, false, false, false, false);
    if (t >= 163) return pause("Final scoring", 166 - t);
    if (t >= 133) return both("End game", 163 - t, false, true);
    double remaining = 163 - t;
    if (t < 33) return new MatchClock("Transition", remaining, 33 - t, false, true,
        true, true, false, false, !redWon && t >= 30, redWon && t >= 30);
    int shift = (int) ((t - 33) / 25);
    double elapsed = t - 33 - 25 * shift;
    boolean red = redWon == (shift % 2 == 1);
    boolean warning = shift < 3 && elapsed >= 22;
    return new MatchClock("Shift " + (shift + 1), remaining, 25 - elapsed, false, true,
        !red, red, red && elapsed < 3, !red && elapsed < 3, !red && warning, red && warning);
  }

  private static MatchClock both(String phase, double left, boolean auto, boolean teleop) {
    boolean warning = !auto && left > 0 && left <= 3;
    return new MatchClock(phase, left, left, auto, teleop, true, true,
        false, false, warning, warning);
  }

  private static MatchClock pause(String phase, double left) {
    return new MatchClock(phase, 0, left, false, false, false, false, true, true, false, false);
  }

  public boolean counts(boolean isRed) {
    return isRed ? red || redGrace : blue || blueGrace;
  }
}
