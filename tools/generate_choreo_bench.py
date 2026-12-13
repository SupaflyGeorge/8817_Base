"""Regenerate SIM-only ChoreoLib v3 test fixtures. No Choreo editor project is needed."""
import json
from math import pi, sin, cos
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "src/main/deploy/choreo"


def point(segment, u):
    # Minimum-jerk progress with zero endpoint velocity and acceleration.
    s = u**3 * (10 - 15*u + 6*u**2)
    if segment == "Straight":
        return 2 + 1.25*s, 4, 0
    if segment == "SCurve":
        return 3.25 - 1.25*s, 4 + 0.50*sin(2*pi*s), 0
    if segment == "Rotate":
        return 2.0 + 0.65*s, 4, pi/2*s
    return 2.65 + 0.65*sin(4*pi*s), 4 + 1.40*sin(2*pi*s), pi/2*(1-s)


def generate(segment, duration):
    rows = []
    count = round(duration / 0.04)
    for i in range(count + 1):
        u = i/count
        h = 0.0001
        p = point(segment, u)
        a, b = point(segment, u-h), point(segment, u+h)
        row = {"t": round(u*duration, 7)}
        for j, (pos, vel, acc) in enumerate(zip(("x","y","heading"), ("vx","vy","omega"), ("ax","ay","alpha"))):
            row[pos] = round(p[j], 7)
            row[vel] = round((b[j]-a[j])/(2*h*duration), 7) if 0 < i < count else 0
            row[acc] = round((b[j]+a[j]-2*p[j])/(h*duration)**2, 7) if 0 < i < count else 0
        # The follower uses velocity feedforward only.
        row.update(fx=[0]*4, fy=[0]*4)
        rows.append(json.dumps(row, separators=(",", ":")))
    name = "Bench" + segment
    events = []
    if segment == "Straight":
        events.append({"name": "OutboundMidpoint", "from": {"targetTimestamp": 0.6, "offset": {"val": 0.0}}})
    data = {"name": name, "version": 3, "events": events,
            "trajectory": {"sampleType": "Swerve", "splits": [0], "samples": "ROWS"}}
    (OUT / (name + ".traj")).write_bytes(
        (json.dumps(data).replace('"ROWS"', '[\n' + ',\n'.join(rows) + '\n]') + '\n').encode())


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    for segment, seconds in [("Straight", 1.20), ("SCurve", 3.2), ("Rotate", 1.6), ("Eight", 6.0)]:
        generate(segment, seconds)
