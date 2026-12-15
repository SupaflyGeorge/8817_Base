"""Regenerate the 8817 SIM navigation grid in blue-origin meters."""
import json
import math
from pathlib import Path

length, width, step = 16.54105, 8.06926, 0.10
# Bound the rotating chassis by its half diagonal plus 5 cm for discretization.
radius = math.hypot(.8255, .9525) / 2 + .05
# Center and half extents. Leave a crossing on each traversable bump.
boxes = [(1.0668, 4.0386, .0254, .5969), (15.4686, 4.318, .0254, .5969)]
for x in (4.5974, 11.938):
    boxes.append((x, width/2, .597, .597))
for x in (4.6251, 11.9149):
    for y in (1.4315, 6.6385):
        boxes.append((x, y, .6731, .1524))

def occupied(x, y):
    if min(x, y, length-x, width-y) < radius:
        return True
    return any(math.hypot(max(0, abs(x-cx)-rx), max(0, abs(y-cy)-ry)) < radius
               for cx, cy, rx, ry in boxes)

grid = [[occupied((i+.5)*step, (j+.5)*step) for i in range(math.ceil(length/step))]
        for j in range(math.ceil(width/step))]
out = Path(__file__).resolve().parents[1] / "src/main/deploy/pathplanner/navgrid.json"
out.write_text(json.dumps(dict(field_size=dict(x=length, y=width), nodeSizeMeters=step,
                               grid=grid), separators=(',', ':')) + '\n')
