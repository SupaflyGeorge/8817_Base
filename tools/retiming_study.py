"""Run or summarize a paired retimed study using fresh JVMs."""
import argparse
import csv
import math
import random
import statistics as st
from benchmark_trials import OUT, limits, run

MODES = ("CONTROL", "LIMITED", "LIMITED+FF", "REFINED", "REFINED+FF")
LEGS = ("BenchStraight", "BenchSCurve", "BenchRotate", "BenchEight")
SEEDS = range(17300, 17330)


def settings(seed):
    rng = random.Random(seed)
    return dict(mass=rng.uniform(125, 130) * 0.45359237, grip=rng.uniform(1, 1.4),
                volts=rng.uniform(10, 12), latency=rng.uniform(30, 80),
                noiseScale=rng.uniform(0.75, 2))


def collect(shard):
    specs = [(mode, 0.25 if mode.endswith("+FF") else 0, "retimed", seed, settings(seed))
             for seed in SEEDS[shard::5] for mode in MODES]
    run(specs, f"retimed{shard}")


def passed(row):
    return (row["passes"] == 4 and row["brownouts"] == 0
            and all(row[leg + key] < 0.20 for leg in LEGS for key in ("RmsM", "EstimatedRmsM")))


def p95(values):
    return sorted(values)[math.ceil(len(values) * 0.95) - 1]


def summarize():
    data = {}
    for shard in range(5):
        with (OUT / f"retimed{shard}.csv").open(newline="") as file:
            for row in csv.DictReader(file):
                key = row.pop("mode"), int(row.pop("seed"))
                if key in data or row.pop("condition") != "retimed":
                    raise ValueError(key)
                values = {k: float(v) for k, v in row.items()}
                if values["scale"] != (0.25 if key[0].endswith("+FF") else 0):
                    raise ValueError(key)
                if not all(map(math.isfinite, values.values())) or any(
                        values[k] != v for k, v in settings(key[1]).items()):
                    raise ValueError(key)
                data[key] = values
    if set(data) != {(m, s) for m in MODES for s in SEEDS}:
        raise ValueError("Incomplete or unexpected pairings")
    for mode in MODES:
        rows = [data[mode, s] for s in SEEDS]
        rms = [r["rms"] for r in rows]
        yaw = [r["BenchRotateYawDeg"] for r in rows]
        print(f"STUDY {mode} pass={sum(map(passed, rows))}/30 "
              f"rmsMean={st.mean(rms):.5f} rmsP95={p95(rms):.5f} "
              f"steerMean={st.mean(r['steer'] for r in rows):.3f} "
              f"limits={sum(map(limits, rows))} joint={sum(passed(r) and limits(r) for r in rows)} "
              f"rotateMiss={sum(y >= 2 for y in yaw)} yawP95={p95(yaw):.3f} yawMax={max(yaw):.3f} "
              f"brownoutRuns={sum(r['brownouts'] > 0 for r in rows)}")
        for seed in SEEDS:
            miss = data[mode, seed]
            if miss["BenchRotateYawDeg"] >= 2:
                print("YAW", mode, seed, "final", miss["BenchRotateYawDeg"],
                      "estimatorError", miss["BenchRotateFinalEstimateYawErrorDeg"],
                      "holdPeak", miss["BenchRotateHoldYawPeakDeg"])
        worst = max(SEEDS, key=lambda s: data[mode, s]["BenchEightRmsM"])
        r = data[mode, worst]
        print(f"EIGHT {mode} seed={worst} rms={r['BenchEightRmsM']:.4f} peak={r['BenchEightPeakM']:.4f} "
              f"at={r['BenchEightPeakTimeS']:.2f}s estimated={r['BenchEightEstimatedAtPeakM']:.4f} "
              f"lowResponse={r['BenchEightLowResponseSeconds']:.2f}s "
              f"saturated={r['BenchEightSaturatedAtPeak']} speedLag={r['BenchEightSpeedLagAtPeakMps']:.3f}")
        print(f"STEER {mode} measuredMean={st.mean(r['measuredSteer'] for r in rows):.3f} "
              f"peakCommand={max(r['maxSteer'] for r in rows):.3f} "
              f"rmsMiss={sum(r['steer'] >= 7 for r in rows)} "
              f"rateMiss={sum(r['maxSteer'] > 22.19 for r in rows)} "
              f"stepMiss={sum(r['maxStep'] > 0.235361 for r in rows)}")
        for leg in LEGS:
            print("LEG", mode, leg, "yawMiss", sum(r[leg+"YawDeg"] >= 2 for r in rows),
                  "endpointMiss", sum(r[leg+"EndpointM"] >= 0.05 for r in rows),
                  "trackingMiss", sum(max(r[leg+"RmsM"], r[leg+"EstimatedRmsM"]) >= .20 for r in rows))
    for candidate, baseline in (("REFINED", "LIMITED"), ("REFINED+FF", "LIMITED+FF"),
                                ("REFINED+FF", "REFINED"), ("REFINED+FF", "CONTROL")):
        diffs = [data[candidate, s]["rms"] - data[baseline, s]["rms"] for s in SEEDS]
        rng = random.Random(8817)
        boot = sorted(st.mean(rng.choices(diffs, k=len(diffs))) for _ in range(5000))
        print(f"PAIRED {candidate} minus {baseline} deltaM={st.mean(diffs):.5f} "
              f"bootstrap95=[{boot[124]:.5f},{boot[4874]:.5f}] wins={sum(d < 0 for d in diffs)}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--shard", type=int, choices=range(5))
    args = parser.parse_args()
    if args.shard is None:
        for shard in range(5):
            collect(shard)
        summarize()
    else:
        collect(args.shard)
