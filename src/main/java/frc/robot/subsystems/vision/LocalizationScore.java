package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import java.util.Arrays;

/** One sample per 20 ms command tick. Motion and recovery use disjoint windows. */
final class LocalizationScore {
  private final double[] errors = new double[LocalizationBenchmark.DRIVE_TICKS];
  private int samples, covered, consecutive;
  private double squares, headingSquares;
  private int recoveryTick = -1;

  void moving(Pose2d estimate, Pose2d truth, boolean fresh) {
    double e = estimate.getTranslation().getDistance(truth.getTranslation());
    double yaw = estimate.getRotation().minus(truth.getRotation()).getDegrees();
    errors[samples++] = e;
    squares += e * e;
    headingSquares += yaw * yaw;
    if (fresh) covered++;
  }

  void recovery(int tick, double meters) {
    consecutive = meters <= 0.05 ? consecutive + 1 : 0;
    if (consecutive == 10 && recoveryTick < 0) recoveryTick = tick;
  }

  record Result(double rms, double p95, double max, double headingRms,
      double coverage, double recoverySeconds, boolean pass) {}

  Result result() {
    if (samples == 0) throw new IllegalStateException("No motion samples");
    double[] sorted = Arrays.copyOf(errors, samples);
    Arrays.sort(sorted);
    double rms = Math.sqrt(squares / samples);
    double p95 = sorted[(int) Math.ceil(0.95 * samples) - 1];
    double heading = Math.sqrt(headingSquares / samples);
    double recovery = recoveryTick < 0 ? -1 : recoveryTick * 0.02;
    return new Result(rms, p95, sorted[samples - 1], heading, (double) covered / samples,
        recovery, rms <= 0.10 && p95 <= 0.20 && heading <= 3 && recovery >= 0 && recovery <= 1);
  }
}
