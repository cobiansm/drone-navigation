# Cost calibration with Webots: replace the model action times by the times measured in 3D
# Input: result files written by the Webots controller (webots/results/<world>_<planner>.json)
# Each file has, per action type, how many were flown and their mean measured time
import dataclasses
import json
import os

from .params import Params

# Active calibration: the times every Webots export plans with (2D sliders keep their own values)
CALIBRATION_FILE = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "webots", "calibration.json"))

# Action type in the Webots report -> model parameter
KINDS = {"turn 45": "t_rot", "move straight": "t_move", "move diagonal": "t_diag"}


def load_results(paths):
    results = []
    for path in paths:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        if "actions" not in data:
            raise ValueError(f"{os.path.basename(path)} is not a Webots result file")
        data["file"] = os.path.basename(path)
        results.append(data)
    return results


# Calibrated times: mean measured time of each action type, weighted by how many were flown
# Returns {param: seconds} and {param: number of actions}; a type never flown is left out
def calibrate(results):
    totals, counts = {}, {}
    for data in results:
        for kind, param in KINDS.items():
            a = data["actions"].get(kind)
            if a and a["count"]:
                totals[param] = totals.get(param, 0.0) + a["mean_time_s"] * a["count"]
                counts[param] = counts.get(param, 0) + a["count"]
    return {k: totals[k] / counts[k] for k in totals}, counts


# Flight time the model predicts for the actions of one Webots run (same route, other costs)
def predict(data, times):
    return sum(a["count"] * times[KINDS[kind]] for kind, a in data["actions"].items() if kind in KINDS)


# Validation per run: measured flight time vs model before calibration vs model after calibration
# With 2+ runs, each run is predicted with the calibration of the OTHER runs (leave one out),
# so the error is measured on data not used to calibrate; with 1 run it is the same data (in sample)
def validate(results):
    default = Params()
    before = {"t_rot": default.t_rot, "t_move": default.t_move, "t_diag": default.t_diag}
    full, _ = calibrate(results)
    rows = []
    for i, data in enumerate(results):
        others = results[:i] + results[i + 1:]
        times = dict(full)
        if others:
            times.update(calibrate(others)[0])                  # types the others never flew: full calibration
        measured = data["flight_time_s"]
        pred_before, pred_after = predict(data, before), predict(data, times)
        rows.append({"file": data["file"], "planner": data.get("planner"), "measured": measured,
                     "before": pred_before, "after": pred_after,
                     "error_before": 100 * (pred_before - measured) / measured if measured else 0.0,
                     "error_after": 100 * (pred_after - measured) / measured if measured else 0.0})
    return rows, len(results) > 1


# Text report for the dashboard / the project report
def summary_text(results):
    times, counts = calibrate(results)
    rows, out_of_sample = validate(results)
    default = Params()
    lines = [f"Calibrated from {len(results)} Webots run(s):"]
    for param, label, old in (("t_rot", "45° turn", default.t_rot), ("t_move", "straight move", default.t_move),
                              ("t_diag", "diagonal move", default.t_diag)):
        if param in times:
            lines.append(f"  {label}: {old:.2f} s -> {times[param]:.2f} s  ({counts[param]} actions)")
        else:
            lines.append(f"  {label}: not flown, kept")
    lines.append("")
    lines.append("Flight time: measured vs model" + ("" if out_of_sample else " (same run used to calibrate)"))
    for r in rows:
        lines.append(f"  {r['file']}: measured {r['measured']:.1f} s | before {r['before']:.1f} s "
                     f"({r['error_before']:+.0f} %) | after {r['after']:.1f} s ({r['error_after']:+.1f} %)")
    if out_of_sample:
        lines.append("  (after = calibrated with the other runs only)")
    return "\n".join(lines)


# Saves the calibration exports will use: times, how many actions each one comes from, source files
def save(results, path=CALIBRATION_FILE):
    times, counts = calibrate(results)
    data = {"times": times, "counts": counts, "files": [r["file"] for r in results]}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    return data


# Saved calibration, or None if there is none (or the file is broken)
def load(path=CALIBRATION_FILE):
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        times = {k: float(v) for k, v in data["times"].items() if k in KINDS.values()}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return None
    return dict(data, times=times) if times else None


# Same parameters with the calibrated action times (the rest, like c_unknown, untouched)
def apply(params, data):
    return dataclasses.replace(params, **data["times"]) if data else params


# One line for the dashboard: which costs a Webots export will plan with
def describe(data):
    if not data:
        return "Webots export: ideal times (no calibration)"
    t = data["times"]
    parts = [f"{label} {t[k]:.2f}s" for k, label in (("t_rot", "turn"), ("t_move", "straight"),
                                                    ("t_diag", "diag")) if k in t]
    return f"Webots export: calibrated ({len(data.get('files', []))} runs)" + chr(10) + ", ".join(parts)
