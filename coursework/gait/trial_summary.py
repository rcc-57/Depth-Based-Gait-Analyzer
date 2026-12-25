# License: Apache 2.0. See LICENSE file in root directory.
# Copyright(c) 2026 RealSense, Inc. All Rights Reserved.
"""Local summary and printable plots from gait-cli output, without RGB images."""

import csv
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def plot(folder, result):
    trace = result["trajectory"]
    events = result["candidates"]
    times = np.array([r["s"] for r in trace])
    units = "м" if result["trajectory_units"] == "m" else "пикс."
    fig, (ax, dots) = plt.subplots(2, 1, figsize=(12, 5), sharex=True,
                                  height_ratios=(4, 1), layout="constrained")
    m = result["metrics"]
    approx, exact = m["approx_cadence_steps_min"], m["cadence_steps_min"]
    def fmt(v):
        return "нет оценки" if v is None else f"{v:.1f}".replace(".", ",")
    rhythm = "нет оценки" if approx is None else "≈ " + fmt(approx)
    fig.suptitle(f"{folder.name}    Каденс, шаг/мин     по ритму {rhythm}     по контактам — {fmt(exact)}",
                 fontweight="bold", fontsize=15)
    for k, (side, label, color) in enumerate([("L", "Левая", "#006e75"), ("R", "Правая", "#ba4c19")]):
        values = np.array([r[side] for r in trace], dtype=float)
        breaks = np.where(np.diff(times) > .05)[0] + 1
        ax.plot(np.insert(times, breaks, np.nan), np.insert(values, breaks, np.nan),
                color=color, label=label, linewidth=1.6, linestyle="--" if k else "-")
        for accepted in (False, True):
            hits = [e["s"] for e in events if e["side"] == side and e["accepted"] == accepted]
            dots.scatter(hits, [1-k]*len(hits), s=28 if accepted else 15, edgecolors=color,
                         facecolors=color if accepted else "none", linewidths=.9)
    ax.legend(ncol=2, loc="lower center", bbox_to_anchor=(.5, 1), frameon=False)
    ax.set_ylabel(f"Носок относительно таза, {units}")
    dots.set_yticks([0, 1], ["П", "Л"])
    dots.set_ylim(-.6, 1.6)
    dots.set_xlabel("Время от первой метки записи, с")
    dots.set_title("Пустые метки — отклонённые максимумы, залитые — принятые контакты", fontsize=10)
    for panel in (ax, dots):
        panel.grid(alpha=.22)
        panel.spines[["right","top"]].set_visible(False)
        panel.margins(x=.01)
    fig.savefig(folder/"trajectory.svg")
    fig.savefig(folder/"trajectory.png", dpi=240)
    plt.close(fig)


def summarize(folder):
    result = json.loads((folder/"result.json").read_text())
    settings, quality = result["settings"],result["quality"]
    rows = read(folder/"landmarks.csv")
    pairs = read(folder/"pairs.csv")
    runtime = (folder.parent/(folder.name+".log")).read_text().splitlines()[-1]
    row = dict(id=folder.name, session=result["session_id"], source=Path(result["source"]).name,
               participant=result["participant"], setup=settings["setup"], status=result["status"],
               belt_kmh=settings["belt_input_kmh"], belt_m_s=settings["belt_speed_input_m_s"],
               speed_source=settings["belt_source"], start_s=settings["start_s"], end_s=settings["end_s"],
               steady_verified=settings["walking_interval"], window=settings["window_method"],
               **{"full_"+key:v for key,v in result["full"].items()},
               paired=len(pairs), expected=result["expected_pairs"], ratio=result["usable_ratio"],
               max_skew_ms=max(abs(float(p["depth_minus_color_ms"])) for p in pairs),
               missing_pose=quality["frames_without_pose"], multiple=quality["frames_multiple_people"],
               method=result["approx_method"], reason=result["reason"], runtime_s=runtime.split()[-1])
    for key, value in result["metrics"].items():
        if isinstance(value, (dict,list)):
            continue
        row[key]=value
        row[key+"_reason"]=result["unavailable"].get(key,"")
    for s, side in [("L","left"),("R","right")]:
        row[s+"_candidates"]=sum(e["side"]==s for e in result["candidates"])
        row[s+"_contacts"]=sum(e["side"]==s for e in result["contacts"])
        for joint in ["hip","knee","ankle","heel","foot_index"]:
            name=side+"_"+joint
            times=[float(p["relative_s"]) for p in rows if p["joint"]==name and p["quality"]=="ok"]
            row[name+"_valid_xyz"]=len(times)
            row[name+"_max_gap_s"]=round(max(np.diff([settings["start_s"],*times,settings["end_s"]])),6)
    plot(folder,result)
    return row


if __name__ == "__main__":
    root=Path(sys.argv[1])
    results=[summarize(root/name) for name in sys.argv[2:]]
    with (root/"trial_summary.csv").open("x",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
