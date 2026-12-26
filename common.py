 
import csv
import sys
import tracemalloc
import numpy as np
import matplotlib
if "ipykernel" not in sys.modules:              
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter, NullFormatter
from planners import (PLANNERS, RANDOM, centre, path_length, path_turning, path_clearance,
                      points_along)

COLOURS = plt.cm.tab10.colors                   # ten clearly different colours, one per planner


# ==================== measuring
def peak_memory_mb(planner, occ, start, goal, **params):
    """Run the planner once with Python's memory tracer switched on.
    Returns the peak memory in megabytes."""
    tracemalloc.start()
    planner(occ, start, goal, **params)
    peak = tracemalloc.get_traced_memory()[1]   # (current, peak) in bytes -> take the peak
    tracemalloc.stop()
    return peak / 1e6


def evaluate(name, occ, occ_raw, start, goal, trials=1, res=1.0, memory=True, **params):
    """Run planner `name` on the planning grid `occ`, `trials` times (a new seed each time).
    The paths are measured against the original grid `occ_raw`.
    res = metres per cell (1.0 gives results in cells).
    Returns one dictionary with the summary numbers and one typical path."""
    planner = PLANNERS[name]
    runs = []
    for t in range(trials):
        # random planners get seed 0, 1, 2, ...; search planners have no seed
        kw = dict(params, seed=t) if name in RANDOM else params
        path, stats = planner(occ, start, goal, **kw)
        run = {"ok": path is not None, "time": stats["time"], "nodes": stats["nodes"],
               "path": path}
        if path is not None:
            run["length"] = path_length(path) * res              # metres
            run["turn"] = path_turning(path)                     # degrees
            run["clear"] = path_clearance(occ_raw, path) * res   # metres to the nearest obstacle
            run["points"] = len(path)                            # number of waypoints
        runs.append(run)
    good = [r for r in runs if r["ok"]]                          # the runs that found a path

    def mean(key, rows):
        return float(np.mean([r[key] for r in rows])) if rows else float("nan")

    result = {
        "planner": name,
        "success": 100.0 * len(good) / len(runs),                # % of runs that found a path
        "length": mean("length", good),
        "length_std": float(np.std([r["length"] for r in good])) if good else float("nan"),
        # the middle value of the measured times: one slow run does not spoil it
        "time": float(np.median([r["time"] for r in runs])),
        "nodes": mean("nodes", runs),
        "memory": float("nan"),
        "turn": mean("turn", good),
        # the worst (smallest) clearance of all runs
        "clear": min((r["clear"] for r in good), default=float("nan")),
        "points": mean("points", good),
        "path": None,
    }
    if good:
        good.sort(key=lambda r: r["length"])
        result["path"] = good[len(good) // 2]["path"]            # middle length = a typical path
    if memory:
        kw = dict(params, seed=0) if name in RANDOM else params
        result["memory"] = peak_memory_mb(planner, occ, start, goal, **kw)
    return result


def save_table(results, fname, unit="m"):
    """Write the results to a CSV file and print them."""
    keys = ["success", "length", "length_std", "time", "nodes", "memory", "turn", "clear",
            "points"]
    with open(fname, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["planner", "success_%", f"length_{unit}", f"length_std_{unit}", "time_s",
                    "nodes", "memory_MB", "turning_deg", f"min_clearance_{unit}", "waypoints"])
        for r in results:
            w.writerow([r["planner"]] + [round(r[k], 4) for k in keys])
    print(f"\n{'planner':15s}{'succ %':>7s}{'length':>9s}{'+-':>7s}{'time s':>9s}{'nodes':>9s}"
          f"{'mem MB':>8s}{'turn deg':>9s}{'clear':>7s}{'wpts':>6s}")
    for r in results:
        print(f"{r['planner']:15s}{r['success']:7.0f}{r['length']:9.1f}{r['length_std']:7.1f}"
              f"{r['time']:9.3f}{r['nodes']:9.0f}{r['memory']:8.2f}{r['turn']:9.0f}"
              f"{r['clear']:7.2f}{r['points']:6.0f}")
    print("saved", fname)


# ==================== figures
def finish(fname):
    """Save the current figure as a PNG file.  Inside Jupyter also show it under the cell."""
    plt.tight_layout()
    plt.savefig(fname, dpi=110)
    print("saved", fname)
    if "ipykernel" in sys.modules:
        plt.show()
    else:
        plt.close()


def plot_paths(occ_raw, results, start, goal, fname, title, city=False):
    """Left: 3-D view of the obstacles and every planner's path.  Right: seen from above."""
    nx, ny, nz = occ_raw.shape
    fig = plt.figure(figsize=(14, 6.5))
    ax = fig.add_subplot(121, projection="3d")
    ax2 = fig.add_subplot(122)
    height = occ_raw.sum(axis=2)                # number of blocked cells in every column
    if city:
        # a city: one grey bar per column (fast to draw)
        x, y = np.nonzero(height)
        ax.bar3d(x, y, np.zeros(len(x)), 1, 1, height[x, y], color="lightgray", alpha=0.45,
                 shade=True)
    else:
        # a toy map: draw every blocked cell as a small cube
        ax.voxels(occ_raw, facecolors="lightgray", edgecolor="gray", alpha=0.35, linewidth=0.2)
    # the map from above: darker = taller
    ax2.imshow(height.T, origin="lower", cmap="Greys", alpha=0.8, extent=[0, nx, 0, ny])
    for r, colour in zip(results, COLOURS):
        if r["path"] is None:
            continue
        p = np.asarray(r["path"], float)
        ax.plot(p[:, 0], p[:, 1], p[:, 2], color=colour, lw=2, label=r["planner"])
        ax2.plot(p[:, 0], p[:, 1], color=colour, lw=1.8, label=r["planner"])
    for cell, colour in ((start, "green"), (goal, "red")):   # start = green dot, goal = red dot
        c = centre(cell)
        ax.scatter(c[0], c[1], c[2], color=colour, s=70)
        ax2.plot(c[0], c[1], "o", color=colour, ms=9)
    ax.set(xlabel="x (cells)", ylabel="y (cells)", zlabel="z (cells)", title=title,
           xlim=(0, nx), ylim=(0, ny), zlim=(0, nz))
    ax2.set(xlabel="x (cells)", ylabel="y (cells)", aspect="equal",
            title="seen from above (darker = taller)")
    if any(r["path"] is not None for r in results):          # a legend needs at least one path
        ax2.legend(fontsize=8, loc="upper left", bbox_to_anchor=(1.01, 1.0))
    finish(fname)


def bar_charts(results, fname, title, unit="m"):
    """One bar chart per measurement, one bar per planner."""
    names = [r["planner"] for r in results]
    panels = [("length", f"path length ({unit})", False),
              ("time", "planning time (s)", True),
              ("nodes", "nodes expanded / tree size", True),
              ("memory", "peak memory (MB)", True),
              ("turn", "total turning (deg)", False)]
    fig, axs = plt.subplots(1, len(panels), figsize=(20, 4.2))
    for ax, (key, label, log) in zip(axs, panels):
        ax.bar(names, [r[key] for r in results], color=COLOURS[:len(names)])
        if key == "length":
            # black line = spread (standard deviation) over the trials
            ax.errorbar(names, [r["length"] for r in results],
                        [r["length_std"] for r in results], fmt="none", color="black", capsize=3)
        if log:
            # logarithmic axis: the values differ by factors of 100 and more
            ax.set_yscale("log")
            ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
            ax.yaxis.set_minor_formatter(NullFormatter())
        ax.set_title(label)
        ax.tick_params(axis="x", rotation=60, labelsize=8)
    fig.suptitle(title)
    finish(fname)


def plot_map(occ_raw, occ_plan, k, fname, title, res):
    """Three views of a map: building heights, the free / blocked cells of layer k,
    and the same layer after inflation (the configuration space)."""
    nx, ny, nz = occ_raw.shape
    ext = [0, nx * res, 0, ny * res]            # axis labels in metres
    fig, axs = plt.subplots(1, 3, figsize=(18, 6))
    im = axs[0].imshow((occ_raw.sum(axis=2) * res).T, origin="lower", cmap="viridis", extent=ext)
    plt.colorbar(im, ax=axs[0], fraction=0.046, label="building height in the grid (m)")
    axs[0].set_title(f"{title}: buildings seen from above")
    axs[1].imshow(occ_raw[:, :, k].T, origin="lower", cmap="Greys", vmin=0, vmax=1, extent=ext)
    axs[1].set_title(f"occupancy grid at {(k + 0.5) * res:.0f} m altitude\n"
                     "black = building, white = free")
    # 0 = free, 1 = added by inflation, 2 = building
    both = occ_raw[:, :, k].astype(float) + occ_plan[:, :, k]
    axs[2].imshow(both.T, origin="lower", cmap="Greys", vmin=0, vmax=2, extent=ext)
    axs[2].set_title("configuration space at the same altitude\n"
                     "black = building, grey = safety margin, white = free")
    for ax in axs:
        ax.set(xlabel="x East (m)", ylabel="y North (m)")
    finish(fname)


def plot_profile(occ_raw, results, res, fname, title):
    """Altitude of every path against the distance flown.
    Grey area = the roofs directly under the A* path (or the first path that exists)."""
    with_path = [r for r in results if r["path"] is not None]
    if not with_path:
        print("no planner found a path, so there is no altitude profile to draw")
        return
    plt.figure(figsize=(12, 4.2))
    ref = next((r for r in with_path if r["planner"] == "A*"), with_path[0])
    for r, colour in zip(results, COLOURS):
        if r["path"] is None:
            continue
        p = points_along(r["path"])                              # many points on the path
        d = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]) * res
        if r is ref:
            # height of the building column under each point of the reference path
            i = np.clip(p[:, 0].astype(int), 0, occ_raw.shape[0] - 1)
            j = np.clip(p[:, 1].astype(int), 0, occ_raw.shape[1] - 1)
            roofs = occ_raw[i, j, :].sum(axis=1) * res
            plt.fill_between(d, roofs, color="lightgray",
                             label=f"roofs under the {r['planner']} path")
        plt.plot(d, p[:, 2] * res, color=colour, label=r["planner"])
    plt.xlabel("distance flown (m)")
    plt.ylabel("altitude (m)")
    plt.title(title)
    plt.legend(fontsize=8, loc="upper left", bbox_to_anchor=(1.01, 1.0))
    finish(fname)
