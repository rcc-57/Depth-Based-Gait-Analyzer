"""Flag ankle excursions for offline video review only, never automatic contacts."""
import csv
import itertools
import json
import sys
from pathlib import Path
import numpy as np


def candidates(times, positions, heights):
    # Longitudinal ankle displacement relative to the hip midpoint.
    forward = positions[:, 4:6] - positions[:, :2].mean(axis=1, keepdims=True)
    for i, t in enumerate(times):
        a = np.searchsorted(times, t - .25)
        b = np.searchsorted(times, t + .25, side="right")
        if min(t-times[a], times[b-1]-t) < .09 or np.max(np.diff(times[a:b])) > .12:
            continue
        for side in (0, 1):
            values = forward[a:b, side]
            if not np.all(np.isfinite(values)) or a + np.argmax(values) != i:
                continue
            lead = forward[i, side] - forward[i, 1-side]
            if not lead >= .10:
                continue
            prominence = forward[i, side] - max(values[:i-a].min(), values[i-a+1:].min())
            if prominence < .06:
                continue
            if not (-.07 <= heights[i, 6+side] <= .15 and -.07 <= heights[i, 8+side] <= .10):
                continue
            yield i, side, float(lead), float(prominence)


def review(folder):
    report = json.loads((folder/"result.json").read_text())
    settings = report["settings"]
    if (settings["walking_mode"] != "overground" or not settings["walking_interval"]
            or not settings["floor"] or report["quality"]["frames_multiple_people"]):
        raise ValueError("Нужен калиброванный участок прохода с одной позой")
    names = [s+"_"+j for j in ("hip","knee","ankle","heel","foot_index") for s in ("left","right")]
    with (folder/"landmarks.csv").open() as f:
        groups = [(int(k), {r["joint"]: r for r in group}) for k, group in
                  itertools.groupby(csv.DictReader(f), key=lambda r: r["color_number"])]
    def read(field):
        return np.array([[float(g[n][field] or "nan") for n in names] for _,g in groups])
    seconds = read("relative_s")[:, 0]
    if not np.all(np.isfinite(seconds)) or not np.all(np.diff(seconds)>0):
        raise ValueError("Нарушена последовательность времени")
    for i, side, lead, prominence in candidates(seconds, read("along_m"), read("height_m")):
        yield (groups[i][0], seconds[i], "LR"[side], round(lead,4), round(prominence,4))


if __name__ == "__main__":
    writer = csv.writer(sys.stdout)
    writer.writerow(["review_frame", "relative_s", "side", "lead_m", "prominence_m"])
    writer.writerows(review(Path(sys.argv[1])))
