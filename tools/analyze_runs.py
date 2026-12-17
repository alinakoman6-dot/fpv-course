from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from typing import Dict, List

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", "fpv_course"))

from fpv_course.core.recorder import load_jsonl, load_map

SERIES = ["#257de0", "#f47230", "#00b894"]
TEXT = "#191919"
MUTED = "#666666"
GRID = "#e6e6e6"
SMOOTHING_ORDER = ["none", "one_iteration", "until_converged"]
SMOOTHING_LABEL = {"none": "none", "one_iteration": "one iteration", "until_converged": "until converged"}

COLUMNS = [
    ("run", "Run"),
    ("scenario", "Scenario"),
    ("smoothing", "Smoothing"),
    ("success", "Success"),
    ("planned_length_m", "Planned length, m"),
    ("travelled_m", "Travelled, m"),
    ("planning_time_ms_mean", "Planning time (mean), ms"),
    ("planning_time_ms_max", "Planning time (max), ms"),
    ("expanded_cells", "Expanded cells"),
    ("replans", "Replans"),
    ("horizontal_moves", "Straight moves"),
    ("diagonal_moves", "Diagonal moves"),
    ("turns", "Turns"),
    ("mission_time_s", "Mission time, s"),
    ("min_obstacle_distance_m", "Min distance, m"),
    ("waypoint_error_mean_m", "Waypoint error (mean), m"),
    ("waypoint_error_max_m", "Waypoint error (max), m"),
]


def find_runs(root: str) -> List[str]:
    runs = []
    for current, _, files in os.walk(root):
        if "summary.json" in files:
            runs.append(current)
    return sorted(runs)


def load_summary(run: str) -> Dict:
    with open(os.path.join(run, "summary.json")) as handle:
        summary = json.load(handle)
    summary["_run"] = run
    return summary


def cell(summary: Dict, key: str):
    if key == "run":
        return os.path.basename(summary["_run"])
    if key == "horizontal_moves":
        return int(summary.get("horizontal_moves", 0)) + int(summary.get("vertical_moves", 0))
    value = summary.get(key)
    if key == "success":
        return "yes" if value else "no"
    if key == "smoothing":
        return SMOOTHING_LABEL.get(value, value)
    return value


def write_tables(summaries: List[Dict], out: str) -> None:
    with open(os.path.join(out, "results.csv"), "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow([title for _, title in COLUMNS])
        for s in summaries:
            writer.writerow([cell(s, key) for key, _ in COLUMNS])
    with open(os.path.join(out, "results.md"), "w") as handle:
        handle.write("| " + " | ".join(title for _, title in COLUMNS) + " |\n")
        handle.write("|" + "---|" * len(COLUMNS) + "\n")
        for s in summaries:
            handle.write("| " + " | ".join(str(cell(s, key)) for key, _ in COLUMNS) + " |\n")
        handle.write("\n")
        write_repeatability(summaries, handle)
        for s in summaries:
            handle.write(f"### {s.get('scenario')} waypoint errors\n\n")
            handle.write("| Waypoint | Target (x; y), m | Actual (x; y), m | e, m |\n|---|---|---|---|\n")
            for w in s.get("waypoints", []):
                handle.write(f"| P{w['index']} | {w['target'][0]:.2f}; {w['target'][1]:.2f} | "
                             f"{w['actual'][0]:.2f}; {w['actual'][1]:.2f} | {w['error']:.3f} |\n")
            handle.write("\n")


REPEAT_KEYS = [("planned_length_m", "Path length, m"), ("travelled_m", "Travelled, m"),
               ("mission_time_s", "Mission time, s"), ("turns", "Turns"),
               ("min_obstacle_distance_m", "Min distance, m"), ("waypoint_error_mean_m", "Waypoint error (mean), m")]


def write_repeatability(summaries: List[Dict], handle) -> None:
    groups: Dict[str, List[Dict]] = {}
    for s in summaries:
        groups.setdefault(str(s.get("scenario")), []).append(s)
    repeated = {k: v for k, v in groups.items() if len(v) > 1}
    if not repeated:
        return
    handle.write("### Repeatability (mean ± standard deviation)\n\n")
    handle.write("| Scenario | Runs | Successful | " + " | ".join(t for _, t in REPEAT_KEYS) + " |\n")
    handle.write("|" + "---|" * (3 + len(REPEAT_KEYS)) + "\n")
    for name, runs in repeated.items():
        cells = []
        for key, _ in REPEAT_KEYS:
            values = np.array([float(r.get(key) or 0.0) for r in runs])
            cells.append(f"{values.mean():.3f} ± {values.std(ddof=1):.3f}")
        ok = sum(1 for r in runs if r.get("success"))
        handle.write(f"| {name} | {len(runs)} | {ok} | " + " | ".join(cells) + " |\n")
    handle.write("\n")


def style_axis(ax) -> None:
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#bbbbbb")
    ax.tick_params(colors=MUTED, labelsize=9)


def plot_smoothing(summaries: List[Dict], out: str) -> None:
    by_mode = {}
    for s in summaries:
        if str(s.get("scenario", "")).startswith("T5") and s.get("smoothing") in SMOOTHING_ORDER:
            by_mode.setdefault(s["smoothing"], s)
    modes = [m for m in SMOOTHING_ORDER if m in by_mode]
    if len(modes) < 2:
        return
    metrics = [
        ("planned_length_m", "Planned path length, m"),
        ("turns", "Number of turns"),
        ("mission_time_s", "Mission time, s"),
        ("min_obstacle_distance_m", "Minimum obstacle distance, m"),
        ("travelled_m", "Travelled distance, m"),
        ("planning_time_ms_mean", "Mean planning time, ms"),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(13, 7))
    labels = [SMOOTHING_LABEL[m] for m in modes]
    for ax, (key, title) in zip(axes.ravel(), metrics):
        values = [float(by_mode[m].get(key) or 0.0) for m in modes]
        bars = ax.bar(labels, values, color=SERIES[:len(modes)], width=0.55, edgecolor="white", linewidth=2)
        for bar, value in zip(bars, values):
            text = f"{value:.0f}" if float(value).is_integer() or value >= 100 else f"{value:.2f}"
            ax.annotate(text,
                        (bar.get_x() + bar.get_width() / 2, bar.get_height()),
                        xytext=(0, 3), textcoords="offset points", ha="center", fontsize=9, color=TEXT)
        ax.set_title(title, fontsize=10, color=TEXT)
        style_axis(ax)
        ax.set_ylim(0, max(values) * 1.18 if max(values) > 0 else 1)
    fig.suptitle("Effect of path smoothing on mission metrics (variant 9, scenario T5)", color=TEXT)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "smoothing_comparison.png"), dpi=150)
    plt.close(fig)


def load_trajectory(run: str):
    path = os.path.join(run, "telemetry.csv")
    if not os.path.isfile(path):
        return None
    rows = list(csv.DictReader(open(path)))
    if not rows:
        return None
    t = np.array([float(r["t"]) for r in rows])
    x = np.array([float(r["x"]) for r in rows])
    y = np.array([float(r["y"]) for r in rows])
    vx = np.array([float(r["vx_cmd"] or 0) for r in rows])
    vy = np.array([float(r["vy_cmd"] or 0) for r in rows])
    state = [r["state"] for r in rows]
    return t, x, y, vx, vy, state


def plot_run(run: str, out: str) -> None:
    summary = load_summary(run)
    name = summary.get("scenario") or os.path.basename(run)
    events = list(load_jsonl(os.path.join(run, "events.jsonl"))) if os.path.isfile(os.path.join(run, "events.jsonl")) else []
    paths = list(load_jsonl(os.path.join(run, "paths.jsonl"))) if os.path.isfile(os.path.join(run, "paths.jsonl")) else []
    fig, ax = plt.subplots(figsize=(10, 6.5))
    map_path = os.path.join(run, "map.npz")
    if os.path.isfile(map_path):
        grid = load_map(map_path)
        image = np.full(grid.data.shape, 0.82)
        image[grid.data >= 0] = 1.0
        image[grid.data >= 65] = 0.15
        extent = [grid.origin_x, grid.origin_x + grid.width * grid.resolution,
                  grid.origin_y, grid.origin_y + grid.height * grid.resolution]
        ax.imshow(image, cmap="gray", vmin=0, vmax=1, origin="lower", extent=extent, interpolation="nearest")
    first = True
    for record in paths:
        stats = record.get("stats", {})
        pts = np.array(record.get("points", []))
        if pts.size == 0:
            continue
        kind = stats.get("kind", "initial")
        color = SERIES[0] if kind == "initial" else SERIES[1]
        label = None
        if kind == "initial" and first:
            label, first = "planned path", False
        elif kind == "replan" and not any(l.get_label() == "replanned path" for l in ax.lines):
            label = "replanned path"
        ax.plot(pts[:, 0], pts[:, 1], color=color, linewidth=2, linestyle="--" if kind == "replan" else "-",
                label=label, zorder=3)
    trajectory = load_trajectory(run)
    if trajectory is not None:
        t, x, y, *_ = trajectory
        ax.plot(x, y, color=SERIES[2], linewidth=1.5, label="actual trajectory", zorder=4)
    targets = next((e.get("targets") for e in events if e.get("event") == "mission_start"), None)
    if targets:
        tx = [p[0] for p in targets]
        ty = [p[1] for p in targets]
        ax.scatter(tx, ty, s=70, marker="o", facecolor="white", edgecolor=TEXT, linewidth=1.5, zorder=5,
                   label="waypoints")
        for i, (px, py) in enumerate(targets, start=1):
            ax.annotate(f"P{i}", (px, py), xytext=(6, 6), textcoords="offset points", fontsize=10, color=TEXT)
        start = next((e.get("start") for e in events if e.get("event") == "mission_start"), None)
        if start:
            ax.scatter([start[0]], [start[1]], s=90, marker="^", color=TEXT, zorder=5, label="start")
    for e in events:
        if e.get("event") == "obstacle_spawned":
            sx, sy = e.get("size", [0.4, 0.4])[:2]
            ax.add_patch(plt.Rectangle((e["x"] - sx / 2, e["y"] - sy / 2), sx, sy, facecolor="#ec4647",
                                       edgecolor="white", linewidth=1, zorder=6))
            ax.annotate(e.get("name", ""), (e["x"], e["y"] - sy / 2), xytext=(0, -12), textcoords="offset points",
                        ha="center", fontsize=8, color=TEXT)
    ax.set_xlabel("x, m")
    ax.set_ylabel("y, m")
    ax.set_aspect("equal")
    ax.set_xlim(-11.5, 2.5)
    ax.set_ylim(-4.5, 4.5)
    ax.legend(loc="upper right", fontsize=8, framealpha=0.9)
    ax.set_title(f"{name}: map, path and trajectory (smoothing: "
                 f"{SMOOTHING_LABEL.get(summary.get('smoothing'), summary.get('smoothing'))})", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"map_{name}.png"), dpi=150)
    plt.close(fig)


def plot_timeline(run: str, out: str) -> None:
    summary = load_summary(run)
    name = summary.get("scenario") or os.path.basename(run)
    trajectory = load_trajectory(run)
    if trajectory is None:
        return
    t, x, y, vx, vy, state = trajectory
    events = list(load_jsonl(os.path.join(run, "events.jsonl")))
    speed = np.hypot(vx, vy)
    fig, ax = plt.subplots(figsize=(10, 3.6))
    ax.plot(t, speed, color=SERIES[0], linewidth=2)
    marks = {"obstacle_spawned": "obstacle spawned", "path_invalidated": "path invalidated",
             "waypoint_reached": None}
    for e in events:
        label = marks.get(e.get("event"))
        if e.get("event") == "path_published" and (e.get("kind") == "replan" or e.get("stats", {}).get("kind") == "replan"):
            label = "new path"
        if label:
            ax.axvline(e["t"], color=MUTED, linewidth=1, linestyle=":")
            ax.annotate(label, (e["t"], 0.78), xytext=(3, 0),
                        textcoords="offset points", rotation=90, fontsize=8, color=TEXT, va="top")
        if e.get("event") == "waypoint_reached":
            ax.axvline(e["t"], color="#bbbbbb", linewidth=1)
            ax.annotate(f"P{e.get('index')}", (e["t"], 0.02), xytext=(3, 0), textcoords="offset points",
                        fontsize=8, color=MUTED)
    ax.set_xlabel("time, s")
    ax.set_ylabel("|v| command, m/s")
    ax.set_ylim(0, 0.8)
    style_axis(ax)
    ax.set_title(f"{name}: horizontal command speed and mission events", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"timeline_{name}.png"), dpi=150)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description="Build result tables and plots from run directories")
    parser.add_argument("--runs", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    runs = find_runs(args.runs)
    if not runs:
        print(f"no runs with summary.json found in {args.runs}")
        return 1
    summaries = [load_summary(r) for r in runs]
    order = {"T2": 0, "T3": 1, "T4": 2, "T5": 3}
    summaries.sort(key=lambda s: (order.get(str(s.get("scenario", ""))[:2], 9),
                                  SMOOTHING_ORDER.index(s["smoothing"]) if s.get("smoothing") in SMOOTHING_ORDER else 9,
                                  os.path.basename(s["_run"])))
    write_tables(summaries, args.out)
    plot_smoothing(summaries, args.out)
    plotted = set()
    for s in summaries:
        if s.get("scenario") in plotted:
            continue
        plotted.add(s.get("scenario"))
        plot_run(s["_run"], args.out)
        plot_timeline(s["_run"], args.out)
    print(open(os.path.join(args.out, "results.md")).read())
    print(f"tables and figures written to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
