package frc.robot.commands;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.Arrays;
import java.util.Locale;

/** Minimum-time path through a discrete playback-rate grid for the four rest-to-rest SIM legs. */
final class BenchmarkTiming {
  private static final int LEVELS = 45;
  private static final int CHECKS = 40;
  private static final double MARGIN = 0.75;
  // Leave yaw correction authority during simultaneous translation and rotation.
  private static final double MAX_YAW_RATE = 1.9;
  // Keep the accelerated turn close to the nominal rotation leg's 3.53 rad/s² peak.
  private static final double MAX_YAW_ACCEL = 3.5;
  private final Trajectory<SwerveSample> path;
  private final double[] timestamps;
  private final double[] rates;

  private BenchmarkTiming(Trajectory<SwerveSample> path) {
    this.path = path;
    timestamps = new double[path.samples().size()];
    rates = new double[timestamps.length];
  }

  static BenchmarkTiming authored(Trajectory<SwerveSample> path) {
    var plan = new BenchmarkTiming(path);
    for (int i = 0; i < plan.rates.length; i++) {
      plan.rates[i] = 1;
      double t = path.samples().get(i).t;
      if (!Double.isFinite(t) || (i > 0 && t <= plan.timestamps[i - 1])) {
        throw new IllegalArgumentException("Invalid timestamp in " + path.name());
      }
      plan.timestamps[i] = t;
    }
    return plan;
  }

  /** Faster travel outside collection. Scale time, velocity, acceleration and marker times together. */
  BenchmarkTiming fastTransit(double on, double off, double wheelLimit, double captureScale) {
    var result = authored(path);
    var nodes = path.samples();
    if (on < 0 || off <= on || off > duration()) return result;
    // Respect the wheel limit on long returns, reserving speed for rotation of the outer module.
    double outbound = 1.06, inbound = 1.08;
    for (var s : nodes) {
      double speed = Math.hypot(s.vx, s.vy) + .403 * Math.abs(s.omega);
      double limit = Math.min(wheelLimit / Math.max(.001, speed),
          Math.sqrt(7.0 / Math.max(.001, Math.hypot(s.ax, s.ay))));
      if (s.t <= on) outbound = Math.min(outbound, limit);
      if (s.t >= off) inbound = Math.min(inbound, limit);
    }
    for (int i = 0; i < nodes.size(); i++) {
      var s = nodes.get(i);
      // Blend into the original pickup speed when the intake deploys in motion.
      double blend = Math.min(1, Math.max(0, (on - s.t) / .60));
      double rate = s.t >= off ? inbound : 1 + blend * (outbound - 1);
      double inside = Math.max(0, Math.min(1, Math.min(s.t - on, off - s.t) / .4));
      result.rates[i] = Math.max(1, rate) * (1 + inside * (captureScale - 1));
      if (i > 0) result.timestamps[i] = result.timestamps[i-1]
          + 2 * (s.t - nodes.get(i-1).t) / (result.rates[i-1] + result.rates[i]);
    }
    return result;
  }

  private static double rate(int level) {
    return ChoreoBenchmark.FAST_PLAYBACK - level * 0.025;
  }

  private static boolean allowed(SwerveSample[] points, double start, double end, double span) {
    // q = (ds/dt)^2 varies linearly in source time s, hence d²s/dt² = q'/2.
    double delta = end * end - start * start;
    for (int j = 0; j <= CHECKS; j++) {
      double speed = Math.sqrt(start * start + delta * j / CHECKS);
      if (Math.abs(points[j].omega * speed) > MAX_YAW_RATE) return false;
      double rateDot = delta / (2 * span);
      double alpha = points[j].alpha * speed * speed + points[j].omega * rateDot;
      if (Math.abs(alpha) > MAX_YAW_ACCEL) return false;
      var values = TrajectoryDemand.demand(points[j], speed, rateDot, 0.045);
      for (int i = 0; i < values.length; i++) {
        if (!(values[i] <= MARGIN * TrajectoryDemand.Model.LIMITS[i])) return false;
      }
    }
    return true;
  }

  static BenchmarkTiming plan(Trajectory<SwerveSample> path) {
    var plan = new BenchmarkTiming(path);
    var nodes = path.samples();
    int n = nodes.size();
    int[][] previous = new int[n][LEVELS];
    double[] cost = new double[LEVELS];
    for (int i = 1; i < n; i++) {
      double s = nodes.get(i - 1).t;
      double span = nodes.get(i).t - s;
      if (!(span > 0)) throw new IllegalArgumentException("Non-increasing source time");
      var points = new SwerveSample[CHECKS + 1];
      for (int j = 0; j <= CHECKS; j++) {
        points[j] = path.sampleAt(s + span * j / CHECKS, false).orElseThrow();
      }
      double[] next = new double[LEVELS];
      Arrays.fill(next, Double.POSITIVE_INFINITY);
      for (int end = 0; end < LEVELS; end++) {
        // Bound adjacent rate changes to 0.10 per fixture interval.
        for (int start = Math.max(0, end - 4); start <= Math.min(LEVELS - 1, end + 4); start++) {
          double candidate = cost[start] + 2 * span / (rate(start) + rate(end));
          if (candidate < next[end] && allowed(points, rate(start), rate(end), span)) {
            next[end] = candidate;
            previous[i][end] = start;
          }
        }
      }
      cost = next;
    }
    int best = 0;
    for (int j = 1; j < LEVELS; j++) if (cost[j] < cost[best]) best = j;
    if (!Double.isFinite(cost[best])) throw new IllegalStateException("No schedule for " + path.name());
    for (int i = n - 1; i >= 0; i--) {
      plan.rates[i] = rate(best);
      best = previous[i][best];
    }
    for (int i = 1; i < n; i++) {
      plan.timestamps[i] = plan.timestamps[i - 1]
          + 2 * (nodes.get(i).t - nodes.get(i - 1).t) / (plan.rates[i] + plan.rates[i - 1]);
    }
    System.out.printf(Locale.ROOT, "TIMING %s normal %.4f fast %.4f planned %.4f rates %.3f..%.3f%n",
        path.name(), path.getTotalTime(), path.getTotalTime() / ChoreoBenchmark.FAST_PLAYBACK,
        plan.duration(), Arrays.stream(plan.rates).min().orElseThrow(),
        Arrays.stream(plan.rates).max().orElseThrow());
    return plan;
  }

  double duration() {
    return timestamps[timestamps.length - 1];
  }

  // Invert each constant-rate-derivative interval to map Choreo event times to the new clock.
  double eventTime(double sourceSeconds) {
    if (!(sourceSeconds >= 0 && sourceSeconds <= path.getTotalTime())) {
      throw new IllegalArgumentException("Event outside " + path.name());
    }
    var nodes = path.samples();
    int i = 0;
    while (i + 2 < nodes.size() && nodes.get(i + 1).t < sourceSeconds) i++;
    double ds = sourceSeconds - nodes.get(i).t;
    double dot = (rates[i + 1] - rates[i]) / (timestamps[i + 1] - timestamps[i]);
    double endRate = Math.sqrt(rates[i] * rates[i] + 2 * dot * ds);
    return timestamps[i] + 2 * ds / (rates[i] + endRate);
  }

  private record Playback(double time, double source, double rate, double dot) {}

  private Playback playback(double time) {
    double t = Math.max(0, Math.min(time, duration()));
    int index = Arrays.binarySearch(timestamps, t);
    int i = Math.min(index >= 0 ? index : -index - 2, timestamps.length - 2);
    double dt = t - timestamps[i];
    double dot = (rates[i + 1] - rates[i]) / (timestamps[i + 1] - timestamps[i]);
    double r = rates[i] + dot * dt;
    double source = path.samples().get(i).t + (rates[i] + r) * dt / 2;
    return new Playback(t, source, r, dot);
  }

  double sourceTime(double time) {
    return playback(time).source();
  }

  SwerveSample sample(double time) {
    var state = playback(time);
    double t = state.time();
    double r = state.rate();
    double dot = state.dot();
    var s = path.sampleAt(state.source(), false).orElseThrow();
    // These fixtures have zero force arrays. The follower consumes pose and velocity.
    return new SwerveSample(t, s.x, s.y, s.heading, s.vx * r, s.vy * r, s.omega * r,
        s.ax * r * r + s.vx * dot, s.ay * r * r + s.vy * dot, s.alpha * r * r + s.omega * dot,
        new double[4], new double[4]);
  }
}
