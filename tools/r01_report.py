"""Summarize completed trials and plot measured trajectories and stop spread."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def summarize(rows):
    keys = ("xy_error", "yaw_error_deg", "path_rmse", "path_max", "duration",
            "max_accel", "max_decel", "max_jerk", "max_angular_accel", "max_angular_jerk",
            "peak_pitch_deg", "rms_pitch_deg",
            "peak_pitch_rate_deg_s", "stop_speed", "stop_yaw_speed", "stop_displacement",
            "settle_time", "stable_duration", "ekf_position_rmse", "ekf_yaw_rmse_deg")
    summary = {"attempts": len(rows), "nav2_succeeded": sum(row["status"] == 4 for row in rows),
               "passed": sum(row["success"] for row in rows)}
    summary["success_rate"] = summary["passed"] / len(rows)
    for key in keys:
        values = np.array([row[key] for row in rows if row.get(key) is not None])
        if values.size:
            summary[key] = {"n": int(values.size), "mean": float(np.mean(values)),
                            "std": float(np.std(values, ddof=1)) if values.size > 1 else None,
                            "rmse": float(np.sqrt(np.mean(values**2))), "max": float(np.max(values))}
    counts = [row["collisions"] for row in rows if row["collisions"] is not None]
    summary["collisions"] = {"count": sum(counts), "trials_measured": len(counts)}
    summary["midrun_stop_restart_count"] = sum(row["midrun_stop_restarts"] for row in rows)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("specification", type=Path)
    parser.add_argument("--prefix", default="")
    parser.add_argument("--mode", choices=("goal", "path", "spin"))
    args = parser.parse_args()
    trials = [row for row in json.loads((args.output / "trials.json").read_text())
              if row["trial"].startswith(args.prefix) and (args.mode is None or row["mode"] == args.mode)]
    if not trials:
        parser.error("No completed trials match the prefix")
    cases = json.loads(args.specification.read_text())
    samples_by_trial = {}
    for row in trials:
        trace = np.loadtxt(args.output / f"{row['trial']}.csv", delimiter=",", skiprows=1)
        samples_by_trial[row["trial"]] = trace
        t = np.arange(trace[0, 0], trace[-1, 0], .10)
        speed = np.interp(t, trace[:, 0], np.linalg.norm(trace[:, 4:6], axis=1))
        active = np.flatnonzero(speed > .035)
        transitions = 0
        if len(active) > 1:
            in_run = speed[active[0]:active[-1]+1]
            edges = np.flatnonzero(np.diff(np.r_[False, in_run < .008, False]))
            transitions = sum((end-start) >= 4 for start, end in zip(edges[::2], edges[1::2]))
        row["midrun_stop_restarts"] = int(transitions)
    summary = summarize(trials)
    targets = {tuple(cases[row["trial"]][1]) for row in trials}
    if len(targets) == 1:
        stops = np.array([[row[key] for key in ("final_x", "final_y", "final_yaw_deg")]
                          for row in trials])
        target = next(iter(targets))
        stops[:, 2] = np.degrees(np.arctan2(np.sin(np.radians(stops[:, 2])-target[2]),
                                           np.cos(np.radians(stops[:, 2])-target[2])))
        summary["stop_centroid_xy"] = np.mean(stops[:, :2], axis=0).tolist()
        summary["stop_centroid_error_m"] = float(np.linalg.norm(np.mean(stops[:, :2], axis=0)-target[:2]))
        if len(stops) > 1:
            summary["stop_std_x_y_yaw_deg"] = np.std(stops, axis=0, ddof=1).tolist()
    (args.output / "statistics.json").write_text(json.dumps(summary, indent=2) + "\n")
    fig, (path_axis, speed_axis, stop_axis) = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")
    for index, row in enumerate(trials):
        label = row["trial"]
        data = samples_by_trial[label]
        plan = np.array(json.loads((args.output / f"{label}_plan.json").read_text()))
        color = f"C{index % 10}"
        path_axis.plot(data[:, 1], data[:, 2], color=color)
        if len(plan):
            path_axis.plot(plan[:, 0], plan[:, 1], "--", color=color, alpha=.45)
        speed_axis.plot(data[:, 0]-data[0, 0], np.linalg.norm(data[:, 4:6], axis=1), color=color)
        x, y, _ = cases[label][1]
        stop_axis.scatter(100*(row["final_x"]-x), 100*(row["final_y"]-y), color=color,
                          marker="o" if row["success"] else "x")
    stop_axis.add_patch(plt.Circle((0, 0), 2, fill=False, linestyle="--", color="#666666"))
    path_axis.set(title="Actual path / reference (dashed)", xlabel="Map X (m)", ylabel="Map Y (m)")
    speed_axis.set(title="Actual translational speed", xlabel="Time (s)", ylabel="Speed (m/s)")
    stop_axis.set(title="Stop error from target", xlabel="Delta X (cm)", ylabel="Delta Y (cm)")
    path_axis.set_aspect("equal", adjustable="datalim")
    stop_axis.set_aspect("equal", adjustable="datalim")
    for axis in (path_axis, speed_axis, stop_axis):
        axis.grid(alpha=.2)
    fig.savefig(args.output / "validation.png", dpi=170)


if __name__ == "__main__":
    main()
