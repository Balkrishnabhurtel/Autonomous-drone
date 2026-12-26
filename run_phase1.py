# %% [markdown]
# # Notebook 2 - Phase I experiments: toy problems and parameter study
#
# This notebook produces every table and figure you need for the **Phase I report**.
# It does not define any algorithm. It only *uses* the functions from the three code files
# in this folder:
#
# | File | What is inside |
# | --- | --- |
# | `maps.py` | the maps (toy maps, cities) and the configuration space |
# | `planners.py` | the eight planners and the collision check |
# | `common.py` | measuring, tables and figures |
#
# Notebook 1 explains all of that code line by line. Here you only run it.
#
# **How to use:** run the cells from top to bottom with `Shift + Enter`.
# The whole notebook takes about 3 minutes. Every result is also saved in the folder `out/`.

# %% [markdown]
# ## Step 0 - Load the code and choose the settings
#
# - `import maps` works because `maps.py` is in the **same folder** as this notebook.
# - `TRIALS` is how many times each random planner (RRT, RRT*, Informed RRT*, PRM) is repeated.
#   A random planner gives a different path on every run, so one run proves nothing.
#   We repeat it with seeds 0, 1, 2, ... and report the average.
# - A search planner (Dijkstra, A*, Weighted A*, Theta*) gives the same path on every run.
#   It is still run 3 times, because a time measured only once is not reliable.
#   Every reported time is the **median** of the runs (the middle value).
# - `SETTINGS` holds planner parameters that differ from the defaults.

# %%
import csv
import os
import numpy as np
import maps
import planners as P
from common import evaluate, save_table, plot_paths, bar_charts, finish
import matplotlib.pyplot as plt

os.makedirs("out", exist_ok=True)               # create the results folder if it is missing
TRIALS = 20                                     # repetitions of each random planner
SETTINGS = {"RRT*": {"max_iter": 3000}, "Informed RRT*": {"max_iter": 3000}}
print("planners:", list(P.PLANNERS))

# %% [markdown]
# ## Part 1 - Every planner on the two toy maps
#
# `run_toy` does four things for one map:
#
# 1. builds the map (`make()` returns the grid, the start cell and the goal cell);
# 2. runs each of the 8 planners with `evaluate` (search planners 3 times, random planners
#    `TRIALS` times);
# 3. prints the table and saves it as a CSV file;
# 4. draws the paths and the bar charts and saves them as PNG files.
#
# The toy maps have **no safety margin**. Lengths are in cells.

# %%
def run_toy(name, make):
    """Run every planner on one toy map; print the table and draw the figures."""
    occ, start, goal = make()                   # build the map
    print(f"===== {name}: grid {occ.shape}, start {start}, goal {goal} =====")
    results = []
    for planner in P.PLANNERS:
        print("  running", planner, flush=True)
        trials = TRIALS if planner in P.RANDOM else 3     # search planners: 3 runs for the time
        results.append(evaluate(planner, occ, occ, start, goal, trials=trials,
                                **SETTINGS.get(planner, {})))
    save_table(results, f"out/p1_{name}_table.csv", unit="cells")
    plot_paths(occ, results, start, goal, f"out/p1_{name}_paths.png", name)
    bar_charts(results, f"out/p1_{name}_bars.png", f"{name}: all planners", unit="cells")
    return results

# %% [markdown]
# ### Toy map 1: a wall with one window
#
# How to read the table:
#
# | Column | Meaning |
# | --- | --- |
# | `succ %` | share of the runs that found a path |
# | `length` and `+-` | mean path length and its standard deviation over the runs |
# | `time s` | median planning time of the runs |
# | `nodes` | cells expanded (search planners), tree size (RRT family), roadmap size (PRM) |
# | `mem MB` | peak memory of one run |
# | `turn deg` | sum of all turning angles: smaller means smoother |
# | `clear` | smallest distance from the path to an obstacle |
# | `wpts` | number of waypoints |

# %%
results_wall = run_toy("toy_wall", maps.toy_wall)

# %% [markdown]
# ### Toy map 2: 70 random boxes

# %%
results_boxes = run_toy("toy_boxes", maps.toy_boxes)

# %% [markdown]
# ## Part 2 - Parameter study on the wall map
#
# One parameter is changed at a time. Everything else stays fixed.
# The next cell only defines helpers:
#
# - `timed_search` runs the grid search 3 times and keeps the median time;
# - `sweep` runs a random planner `TRIALS` times for each value of one parameter;
# - `report` prints one study as a table and remembers it for the CSV file;
# - `draw_panel` draws one study; `quick_plot` shows it right away.
#
# Every study table has the same columns: value, success %, length, nodes, time.

# %%
occ, start, goal = maps.toy_wall()
study = {}                                      # study["a"] = the table of study (a), and so on
rows = []                                       # every line of every study, for one CSV file


def timed_search(grid, **settings):
    """Run the grid search 3 times.  The path is the same each time; keep the median time."""
    runs = [P.grid_search(grid, start, goal, **settings) for _ in range(3)]
    path, stats = runs[0]
    return path, dict(stats, time=float(np.median([st["time"] for _, st in runs])))


def sweep(planner, key, values, **fixed):
    """Run a random planner TRIALS times for every value of one parameter.
    Returns one row per value: value, success %, mean length, mean nodes, median time."""
    table = []
    for v in values:
        runs = [planner(occ, start, goal, seed=t, **{key: v}, **fixed) for t in range(TRIALS)]
        lengths = [P.path_length(path) for path, _ in runs if path is not None]
        table.append([v, 100 * len(lengths) / TRIALS,
                      np.mean(lengths) if lengths else np.nan,
                      np.mean([st["nodes"] for _, st in runs]),
                      np.median([st["time"] for _, st in runs])])
    return np.array(table)


def report(key, label, table):
    """Print one study and remember it."""
    study[key] = np.array(table, float)
    print(f"{label}\n   value  success%   length    nodes   time s")
    for row in study[key]:
        v, ok, length, nodes, t = row[:5]
        print(f"  {v:6g} {ok:8.0f} {length:9.2f} {nodes:8.0f} {t:8.3f}")
        rows.append([label, v, ok, length, nodes, t])


def two_lines(ax, x, y_left, label_left, y_right, label_right, title, xlabel):
    """A blue line on the left axis and a red dashed line on the right axis."""
    ax.plot(x, y_left, "o-", color="tab:blue")
    ax.set_xlabel(xlabel)
    ax.set_ylabel(label_left, color="tab:blue")
    ax.set_title(title)
    right = ax.twinx()
    right.plot(x, y_right, "s--", color="tab:red")
    right.set_ylabel(label_right, color="tab:red")


def two_bars(ax, labels, left, label_left, right_values, label_right, title):
    """Blue bars on the left axis and red bars on the right axis."""
    x = np.arange(len(labels))
    ax.bar(x - 0.2, np.nan_to_num(left), 0.4, color="tab:blue")
    right = ax.twinx()
    right.bar(x + 0.2, np.nan_to_num(right_values), 0.4, color="tab:red")
    ax.set_xticks(x, labels)
    ax.set_ylabel(label_left, color="tab:blue")
    right.set_ylabel(label_right, color="tab:red")
    ax.set_title(title)


def draw_panel(ax, key):
    """Draw the study with this key on the axis ax."""
    t = study[key]
    if key == "a":
        two_lines(ax, t[:, 0], t[:, 3], "cells expanded", t[:, 2], "path length (cells)",
                  "(a) A*: heuristic weight w", "w   (0 = Dijkstra, 1 = A*)")
    elif key == "b":
        ax.bar(["6 neighbours", "26 neighbours"], t[:, 2], color=["tab:blue", "tab:orange"])
        ax.set_ylabel("path length (cells)")
        ax.set_title(f"(b) A*: connectivity (expanded {t[0, 3]:.0f} and {t[1, 3]:.0f} cells)")
    elif key == "c":
        two_lines(ax, t[:, 0], t[:, 2], "mean path length (cells)", t[:, 3],
                  "mean tree size (nodes)", "(c) RRT: step size", "step (cells)")
    elif key == "d":
        two_lines(ax, t[:, 0], t[:, 2], "mean path length (cells)", t[:, 3],
                  "mean tree size (nodes)", "(d) RRT: goal bias",
                  "probability of aiming at the goal")
    elif key == "e":
        two_lines(ax, t[:, 0], t[:, 2], "mean path length (cells)", t[:, 4], "median time (s)",
                  "(e) RRT*: iterations", "max_iter")
    elif key == "f":
        two_lines(ax, t[:, 0], t[:, 1], "success (%)", t[:, 2], "mean path length (cells)",
                  "(f) PRM: number of samples", "n_samples")
    elif key == "g":
        two_bars(ax, ["margin 0", "margin 1", "margin 2"], t[:, 2], "path length (cells)",
                 t[:, 5], "clearance to the wall (cells)", "(g) A*: safety margin")
        ax.text(2, t[0, 2] / 2, "no path:\nthe window\nis closed", ha="center")
    elif key == "h":
        two_bars(ax, ["RRT", "RRT + shortcut"], t[:, 0], "path length (cells)",
                 t[:, 1], "total turning (deg)", "(h) shortcut smoothing")


def quick_plot(key):
    """Show one study in a small figure of its own."""
    fig, ax = plt.subplots(figsize=(6.5, 4))
    draw_panel(ax, key)
    finish(f"out/p1_param_{key}.png")

# %% [markdown]
# ### (a) Heuristic weight `w` of the grid search
#
# The search always expands the cell with the smallest
#
# $$f = g + w \cdot h$$
#
# - $g$ = cost of the path from the start to this cell (known exactly);
# - $h$ = straight-line distance from this cell to the goal (an estimate);
# - $w$ = how strongly the search trusts the estimate.
#
# `w = 0` is Dijkstra, `w = 1` is A*, `w > 1` is Weighted A*.
# **What to look for:** the number of expanded cells (blue) falls as `w` grows;
# the path length (red) stays optimal up to some `w` and then grows.

# %%
W = [0, 1, 1.2, 1.5, 2, 3, 5]
runs = [timed_search(occ, w=w) for w in W]
report("a", "(a) grid search: heuristic weight w",
       [[w, 100, P.path_length(p), st["nodes"], st["time"]] for w, (p, st) in zip(W, runs)])
quick_plot("a")

# %% [markdown]
# ### (b) Connectivity: 6 or 26 neighbours
#
# With 6 neighbours the drone may only move along x, y or z, like a staircase.
# With 26 neighbours it may also move diagonally.
# **What to look for:** the 6-neighbour path is much longer.

# %%
runs = [timed_search(occ, conn=c) for c in (6, 26)]
report("b", "(b) grid search: connectivity",
       [[c, 100, P.path_length(p), st["nodes"], st["time"]] for c, (p, st) in zip((6, 26), runs)])
quick_plot("b")

# %% [markdown]
# ### (c) RRT: step size
#
# `step` is how far the tree grows in one iteration, in cells.
# **What to look for:** a larger step needs fewer nodes (red), because each node covers
# more distance.

# %%
report("c", "(c) RRT: step size (cells)", sweep(P.rrt, "step", [1, 2, 3, 5, 8], max_iter=5000))
quick_plot("c")

# %% [markdown]
# ### (d) RRT: goal bias
#
# `goal_bias` is the probability that an iteration aims straight at the goal instead of
# at a random point.
# **What to look for:** with 0 the tree wanders and the paths are long; a moderate bias
# gives shorter paths with fewer nodes.

# %%
report("d", "(d) RRT: goal bias",
       sweep(P.rrt, "goal_bias", [0.0, 0.05, 0.1, 0.3, 0.6], max_iter=5000))
quick_plot("d")

# %% [markdown]
# ### (e) RRT*: number of iterations
#
# RRT* does not stop at the first path. It keeps improving the tree until `max_iter`.
# **What to look for:** more iterations give a shorter path (blue) and cost more time (red).
# With few iterations it sometimes finds no path at all (see `success%` in the table).

# %%
report("e", "(e) RRT*: number of iterations",
       sweep(P.rrt_star, "max_iter", [250, 500, 1000, 2000, 4000]))
quick_plot("e")

# %% [markdown]
# ### (f) PRM: number of samples
#
# PRM scatters `n_samples` random points and joins neighbours.
# **What to look for:** with few samples the roadmap often does not connect start and goal
# through the window (low success, blue). More samples raise the success rate and tend to
# shorten the path (red). The trend is not perfectly smooth, because `TRIALS` runs are a
# small sample.

# %%
report("f", "(f) PRM: number of samples",
       sweep(P.prm, "n_samples", [50, 100, 200, 400, 800, 1600]))
quick_plot("f")

# %% [markdown]
# ### (g) Safety margin (configuration space)
#
# The wall map is inflated by 0, 1 and 2 cells with `maps.inflate`, and A* plans in the
# inflated map. The clearance is measured against the **original** wall.
# **What to look for:** a larger margin gives a longer but safer path. With a margin of
# 2 cells the 5 x 4 cell window is completely closed, so no path exists.

# %%
table = []
for margin in (0, 1, 2):
    grid = maps.inflate(occ, margin)            # the configuration space for this margin
    path, st = timed_search(grid)               # default settings of grid_search = A*
    if path is None:
        table.append([margin, 0, np.nan, st["nodes"], st["time"], np.nan])
    else:
        table.append([margin, 100, P.path_length(path), st["nodes"], st["time"],
                      P.path_clearance(occ, path)])
report("g", "(g) A*: safety margin (cells)", table)
print("   clearance to the real wall for margin 0, 1, 2:", np.round(study["g"][:, 5], 2),
      "(nan = no path)")
quick_plot("g")

# %% [markdown]
# ### (h) Shortcut smoothing of RRT paths
#
# `P.shortcut` picks two waypoints at random and joins them directly when the straight
# line is free.
# **What to look for:** the path becomes shorter and the total turning drops sharply.

# %%
before, after = [], []
for t in range(TRIALS):
    path, _ = P.rrt(occ, start, goal, seed=t)
    smooth = P.shortcut(occ, path, seed=t)
    before.append([P.path_length(path), P.path_turning(path)])
    after.append([P.path_length(smooth), P.path_turning(smooth)])
study["h"] = np.array([np.mean(before, axis=0), np.mean(after, axis=0)])
print(f"(h) shortcut smoothing of RRT paths (mean of {TRIALS} runs)")
print(f"   length  {study['h'][0, 0]:.1f} -> {study['h'][1, 0]:.1f} cells")
print(f"   turning {study['h'][0, 1]:.0f} -> {study['h'][1, 1]:.0f} degrees")
rows.append(["(h) RRT raw", 0, 100, study["h"][0, 0], study["h"][0, 1], 0])
rows.append(["(h) RRT + shortcut", 1, 100, study["h"][1, 0], study["h"][1, 1], 0])
quick_plot("h")

# %% [markdown]
# ### All eight studies in one figure, and one CSV file
#
# Use `out/p1_parameter_study.png` in the report. The numbers are in
# `out/p1_parameter_study.csv`.

# %%
fig, axes = plt.subplots(2, 4, figsize=(22, 9.5))
for ax, key in zip(axes.ravel(), "abcdefgh"):
    draw_panel(ax, key)
finish("out/p1_parameter_study.png")
with open("out/p1_parameter_study.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["study", "value", "success_%", "length_cells", "nodes (turning for h)", "time_s"])
    w.writerows(rows)
print("saved out/p1_parameter_study.csv")
print("Phase I finished. Open the folder out/ to see all figures and tables.")
