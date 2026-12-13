"""Report the 300-run experiment. All intervals use paired camera seeds where possible."""
from pathlib import Path
import csv
import math
import statistics as st
from benchmark_trials import OUT, STRESS, GAINS, limits


def read(path):
    with path.open() as src:
        return [{k: v if k in ("mode", "condition") else float(v) for k, v in row.items()}
                for row in csv.DictReader(src)]


def stats(values):
    n = len(values)
    mean = st.mean(values)
    se = st.stdev(values) / math.sqrt(n)
    margin = {5: 2.776, 10: 2.262, 30: 2.045}[n] * se
    return [mean, st.median(values), st.stdev(values), mean-margin, mean+margin]


def report(label, rows, writer):
    print(label, " ".join(f"{k}={st.mean(r[k] for r in rows):.6f}"
          for k in ("rms", "eight", "steer", "wheel", "endpoint", "heading", "driveJoules", "brownouts", "passes")))
    for key in sorted(set(rows[0]) - {"condition", "mode", "scale", "seed"}):
        values = [r[key] for r in rows]
        writer.writerow([label, key, len(rows), *stats(values), min(values), max(values)])


def main():
    gain = read(OUT / "gain.csv")
    data = sum((read(OUT / f"validation{i}.csv") for i in range(5)), [])
    if len(gain) != 60 or len(data) != 240 or len({(r["seed"], r["mode"]) for r in data}) != 240:
        raise ValueError("Incomplete study")
    with (OUT / "summary.csv").open("w", newline="") as out:
        w = csv.writer(out)
        w.writerow(["group","metric","n","mean","median","sd","lower95","upper95","min","max"])
        for g in GAINS:
            report(f"gain-{g}", [r for r in gain if r["scale"] == g], w)
        for condition in ("normal", *STRESS):
            groups = {}
            for mode in ("CONTROL","LIMITED","LIMITED+FF"):
                group = sorted((r for r in data if r["mode"] == mode and r["condition"] == condition),
                               key=lambda r: r["seed"])
                if len(group) != (30 if condition == "normal" else 5):
                    raise ValueError(condition)
                report(condition+" "+mode, group, w)
                groups[mode] = group
            if condition != "normal":
                continue
            ff = groups["LIMITED+FF"]
            gates = {"rms": st.mean(r["rms"] for r in ff) < .04,
                     "eight": max(r["eight"] for r in ff) < .12,
                     "endpoint": max(r["endpoint"] for r in ff) < .01,
                     "heading": max(r["heading"] for r in ff) < 1,
                     "step": all(limits(r) and r["wheel"] <= .066 for r in ff),
                     "complete": all(r["passes"] == 4 for r in ff),
                     "brownouts": sum(r["brownouts"] for r in ff) <= sum(r["brownouts"] for r in groups["CONTROL"])}
            for mode in ("CONTROL","LIMITED"):
                pairs = list(zip(ff, groups[mode]))
                if any(a["seed"] != b["seed"] for a,b in pairs):
                    raise ValueError("Mismatched trials")
                diffs = [a["rms"]-b["rms"] for a,b in pairs]
                result = stats(diffs)
                print("FF minus", mode, "RMS mean,median,sd,95% CI", result)
                w.writerow(["FF minus "+mode,"rms",len(diffs),*result,min(diffs),max(diffs)])
                gates["beats "+mode] = result[-1] < 0
            print("Selected multiplier", ff[0]["scale"], "GATES", gates, "PROMOTE", all(gates.values()))


if __name__ == "__main__":
    main()
