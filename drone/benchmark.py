# Benchmark: runs several planners on the same maps and parameters and collects their metrics
import csv
import math
import statistics
import time
from dataclasses import replace

from .baselines import reachable
from .known_map import KnownMap
from .planners import PLANNERS
from .scenario import generate
from .simulation import Simulation, optimal_cost

# Metrics averaged in the summary (successful runs only)
AVERAGED = ("time", "ratio", "turns", "moves", "replans", "expanded", "cpu_ms", "discovered")
CSV_COLUMNS = ("map", "seed", "planner", "status", "success", "time", "optimal", "ratio", "turns", "moves",
               "replans", "expanded", "cpu_ms", "discovered", "actions")


# Runs one planner to the end and returns its metrics as a dict
def run_one(scenario, p, name):
    sim = Simulation(scenario, p, PLANNERS[name]())
    start = time.perf_counter()
    sim.run()
    wall = time.perf_counter() - start
    m = sim.metrics()[0]
    return {"planner": name, "status": m["status"], "success": m["success"], "time": m["time"],
            "turns": m["turns"], "moves": m["moves"], "replans": m["replans"], "expanded": m["expanded"],
            "cpu_ms": m["cpu_ms"], "run_ms": wall * 1000, "actions": sim.actions,
            "discovered": sim.kmap.percent(), "history": list(sim.history)}


# Runs every selected planner on the same scenario
# Adds the ratio against the optimal time (whole map known); progress(i, n, name) is called before each run
def run_benchmark(scenario, p, names, progress=None):
    if not scenario.drones or not scenario.goals:
        raise ValueError("The scenario needs one drone and one goal")
    best = optimal_cost(scenario, p, PLANNERS["A*"]())
    results = []
    for i, name in enumerate(names):
        if progress:
            progress(i, len(names), name)
        row = run_one(scenario, p, name)
        row["optimal"] = best
        row["ratio"] = row["time"] / best if row["success"] and best not in (None, 0, math.inf) else None
        results.append(row)
    return results


# Maps for the benchmark: same type, size and density, consecutive seeds from p.seed
# Skips maps where the goal cannot be reached (every planner would fail the same way)
def benchmark_maps(p, count, max_tries=None):
    maps, skipped, seed = [], 0, p.seed
    limit = p.seed + (max_tries or count * 10)
    while len(maps) < count and seed < limit:
        scn = generate(p.map_type, p.size, p.density, seed)
        if scn.drones and scn.goals and reachable(KnownMap.full(scn), scn.drones[0][:2], scn.goals[0]):
            maps.append((seed, scn))
        else:
            skipped += 1
        seed += 1
    return maps, skipped


# Runs every planner on `count` maps (or only on `scenario` when given)
# progress(done, total, text) is called before each run | it may raise to cancel
def run_maps(p, names, count=1, scenario=None, progress=None):
    if scenario is not None:
        maps, skipped = [(None, scenario)], 0
    else:
        maps, skipped = benchmark_maps(p, count)
    if not maps:
        raise ValueError("No map with a reachable goal for these settings")
    runs, total = [], len(maps) * len(names)
    for k, (seed, scn) in enumerate(maps, start=1):
        p_map = p if seed is None else replace(p, seed=seed)

        def step(i, n, name, k=k):
            if progress:
                progress((k - 1) * len(names) + i, total, f"Map {k}/{len(maps)} · {name}")

        for row in run_benchmark(scn, p_map, names, step):
            row["map"], row["seed"] = k, seed
            runs.append(row)
    return {"runs": runs, "summary": summarize(runs, names), "maps": len(maps), "skipped": skipped}


# Per planner: success count + mean (and std) of each metric over its successful runs
def summarize(runs, names):
    summary = []
    for name in names:
        rows = [r for r in runs if r["planner"] == name]
        ok = [r for r in rows if r["success"]]
        item = {"planner": name, "runs": len(rows), "success": len(ok),
                "ratios": [r["ratio"] for r in ok if r["ratio"] is not None]}
        for key in AVERAGED:
            values = [r[key] for r in ok if r[key] is not None]
            item[key] = statistics.fmean(values) if values else None
            item[key + "_std"] = statistics.pstdev(values) if len(values) > 1 else 0.0
        item["history"] = rows[0]["history"] if len(rows) == 1 else None
        item["status"] = rows[0]["status"] if len(rows) == 1 else None
        summary.append(item)
    return summary


# One line per run (map + planner) for the report
def save_csv(runs, path):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS, extrasaction="ignore")
        writer.writeheader()
        for row in runs:
            writer.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in row.items()})
