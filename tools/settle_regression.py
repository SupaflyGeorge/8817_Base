"""Repeat the normal-speed LIMITED test in isolated simulation JVMs."""
from benchmark_trials import run

SEEDS = range(19000, 19060)
LEGS = ("BenchStraight", "BenchSCurve", "BenchRotate", "BenchEight")


def main():
    rows = run([("LIMITED", 0, "normal", seed) for seed in SEEDS], "settling")
    failures = set()
    for leg in LEGS:
        worst = max(rows, key=lambda r: r[leg + "EndpointM"])
        misses = [r for r in rows if r[leg + "EndpointM"] >= 0.05 or r[leg + "YawDeg"] >= 2
                  or max(r[leg + "RmsM"], r[leg + "EstimatedRmsM"]) >= 0.20]
        failures.update(r["seed"] for r in misses)
        print("SETTLE", leg, "misses", len(misses), "maxEndpoint", worst[leg + "EndpointM"])
        for row in misses or [worst]:
            print("DETAIL", leg, row["seed"], *(k + "=" + str(round(row[leg+k], 5)) for k in
                  ("EndpointM", "EstimatedEndpointM", "EstimatorGapM", "FinalRequestMps",
                   "FinalMaxWheelMps", "YawDeg", "RmsM", "LowResponseSeconds")))
    print("SETTLE full motion passes", len(rows) - len(failures), "of", len(rows))
    print("SETTLE peak steering", max(r["maxSteer"] for r in rows),
          "peak step", max(r["maxStep"] for r in rows))
    if any(r["maxSteer"] > 22.19 or r["maxStep"] > 0.235361 for r in rows):
        raise RuntimeError("Constrained command limit exceeded")


if __name__ == "__main__":
    main()
