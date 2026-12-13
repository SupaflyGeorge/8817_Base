"""Isolated PR13 trials. Run gradlew benchmarkClasspath first. Python 3.10+, JDK 17."""
import argparse
import concurrent.futures
import csv
import json
import math
import os
from pathlib import Path
import random
import statistics as st
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build/benchmark"
NATIVE = ROOT / "build/jni/release"
GAINS = (0, 0.25, 0.5, 0.75, 1.0, 1.25)
STRESS = ("11V", "10V", "slick", "grip", "heavy", "light", "latency", "dropout", "reversal", "fast")


def trial(spec):
    mode, scale, condition, seed, *extra = spec
    settings = extra[0] if extra else {}
    env = os.environ.copy()
    for key in ("LD_LIBRARY_PATH", "DYLD_LIBRARY_PATH", "PATH"):
        env[key] = str(NATIVE) + os.pathsep + env.get(key, "")
    cmd = ["java", "-Xmx768m", "-XX:TieredStopAtLevel=1", "-XX:ActiveProcessorCount=2",
           "-Djava.library.path=" + str(NATIVE),
           *(f"-Dbench.{k}={v}" for k, v in settings.items()), "@build/benchmark/java.args",
           "frc.robot.commands.BenchmarkTrial", mode, str(scale), condition, str(seed)]
    process = subprocess.run(cmd, cwd=ROOT, env=env, text=True, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, timeout=100)
    lines = [x for x in process.stdout.splitlines() if x.startswith("TRIAL_JSON ")]
    if process.returncode or not lines:
        raise RuntimeError(f"{spec} failed\n{process.stdout[-3500:]}")
    row = json.loads(lines[-1].split(" ", 1)[1])
    if not all(map(math.isfinite, row.values())):
        raise ValueError(spec)
    return dict(mode=mode, scale=scale, condition=condition, seed=seed, **settings, **row)


def run(specs, name):
    random.Random(8817).shuffle(specs)
    rows = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        with (OUT / (name + ".csv")).open("w", newline="") as out:
            for row in pool.map(trial, specs):
                if not rows:
                    writer = csv.DictWriter(out, fieldnames=sorted(row))
                    writer.writeheader()
                rows.append(row)
                writer.writerow(row)
                out.flush()
                if len(rows) % 10 == 0:
                    print(name, len(rows), "/", len(specs), flush=True)
    return rows


def limits(row):
    return row["steer"] < 7 and row["maxSteer"] <= 22.19 and row["maxStep"] <= 0.235361


def select():
    rows = run([("FF", g, "normal", 1000+i) for g in GAINS for i in range(10)], "gain")
    choices = []
    for g in GAINS:
        group = [r for r in rows if r["scale"] == g]
        rms = st.mean(r["rms"] for r in group)
        eligible = all(limits(r) and r["passes"] == 4 and r["brownouts"] == 0 for r in group)
        print("GAIN", g, "rms", round(rms, 6), "eligible", eligible, "passes", sum(r["passes"] for r in group))
        if g and eligible:
            choices.append((rms, g))
    if not choices:
        raise RuntimeError("No nonzero candidate met steering and stability gates")
    gain = min(choices)[1]
    print("SELECTED", gain)
    (OUT / "gain.txt").write_text(str(gain))
    if os.getenv("GITHUB_OUTPUT"):
        with open(os.environ["GITHUB_OUTPUT"], "a") as out:
            print(f"scale={gain}", file=out)
    return gain


def validate(gain, shard):
    specs = []
    for mode in ("CONTROL", "LIMITED", "LIMITED+FF"):
        scale = gain if mode == "LIMITED+FF" else 0
        specs.extend((mode, scale, "normal", 2000+shard*6+i) for i in range(6))
        specs.extend((mode, scale, condition, 3000+10*j+shard) for j, condition in enumerate(STRESS))
    run(specs, f"validation{shard}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--phase", choices=["select", "validate", "all"], default="all")
    parser.add_argument("--shard", choices=range(5), type=int)
    parser.add_argument("--scale", type=float, choices=GAINS)
    args = parser.parse_args()
    gain = select() if args.phase != "validate" else args.scale
    if args.phase != "select":
        if not gain:
            sys.exit("Supply --scale for validation")
        for shard in range(5) if args.shard is None else [args.shard]:
            validate(gain, shard)
