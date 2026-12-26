# %% [markdown]
# # Notebook 3 - Phase II experiments: a drone flight across a city
#
# This notebook produces every table and figure you need for the **Phase II report**:
# the map, the configuration space, the paths of all eight planners, their comparison,
# the waypoint file and a resolution study.
#
# Like Notebook 2 it only *uses* the code in `maps.py`, `planners.py` and `common.py`.
# Notebook 1 explains that code line by line.
#
# **How to use:** choose the settings in the first code cell, then run all cells from
# top to bottom. With the default settings it takes about 2 minutes.

# %% [markdown]
# ## Step 0 - Settings
#
# | Setting | Meaning |
# | --- | --- |
# | `MAP` | `"synthetic"` = invented city (no internet). `"colliders"` = San Francisco from `colliders.csv`. `"osm"` = real buildings from OpenStreetMap |
# | `CITY` | only for `"osm"`: a name from the list `maps.CITIES`, for example `"odu"` |
# | `LAT`, `LON` | only for `"osm"`: your own place, instead of `CITY` |
# | `OSM_FILE` | only for `"osm"`: a `.osm` file you exported by hand, instead of a download |
# | `DIST` | only for an `"osm"` download: half the side of the square area in metres (500 gives 1 km x 1 km) |
# | `RES` | cell size in metres |
# | `CEILING` | highest allowed altitude in metres (the top of the grid) |
# | `SAFETY` | distance to keep from buildings in metres |
# | `ALT` | altitude of the start and the goal in metres |
# | `START`, `GOAL` | `(x, y)` in metres from the south-west corner. `None` = opposite corners |
# | `TRIALS` | repetitions of each random planner |
#
# **To use another map:** change the values in the lines of the code cell below (do not add
# new lines), then run all cells again with **Run -> Run All Cells**.
#
# | Map | Lines to change in the code cell |
# | --- | --- |
# | San Francisco | `MAP = "colliders"` |
# | ODU campus | `MAP = "osm"`, `CITY = "odu"`, `RES = 5`, `CEILING = 30`, `ALT = 17.5` |
# | Midtown Manhattan | `MAP = "osm"`, `CITY = "newyork"` |
# | Any place by its coordinates | `MAP = "osm"`, `LAT, LON = 27.7172, 85.3240` |
# | A file you exported by hand | `MAP = "osm"`, `OSM_FILE = "map.osm"` |
#
# The `"osm"` maps need `pip install osmnx pyproj`, and internet unless you use a file.
#
# **How the settings work together**
#
# - Keep `CEILING` close to the height of the buildings. If the ceiling is far above every
#   roof, the drone simply flies over everything and all planners return a straight line.
# - `ALT` must be below `CEILING`.
# - In the configuration space every building grows by at least one cell on each side.
#   A street stays open only if it is wider than about 3 cells.
#   With `RES = 10` most city streets close, and the drone must fly over the roofs.
#   For flights between buildings use `RES = 5` or smaller.
# - `SAFETY` acts in steps. Every value from just above 0 up to `RES` blocks exactly one
#   layer of cells around the buildings, so all these values give the same result.
#   Only a `SAFETY` larger than `RES` blocks more.
# - If no planner finds a path, the configuration space is closed between start and goal.
#   Use a smaller `RES` or a higher `CEILING`.

# %%
MAP = "synthetic"                               # "synthetic", "colliders" or "osm"
CITY = None                                     # for "osm": a name from maps.CITIES
LAT, LON = None, None                           # for "osm": or your own latitude, longitude
OSM_FILE = None                                 # for "osm": or a file exported by hand
DIST = 500                                      # half the side of the area (m)
RES = 10                                        # cell size (m)
CEILING = 120                                   # highest allowed altitude (m)
SAFETY = 5                                      # distance to keep from buildings (m)
ALT = 35                                        # altitude of start and goal (m)
START, GOAL = None, None                        # (x, y) in metres, or None
TRIALS = 10                                     # repetitions of each random planner

import csv
import os
import numpy as np
import maps
import planners as P
from common import evaluate, save_table, plot_paths, bar_charts, plot_map, plot_profile

os.makedirs("out", exist_ok=True)
tag = "p2_" + (CITY or MAP)                     # every output file name starts with this
print("output files will start with: out/" + tag)

# %% [markdown]
# ## Step 1 to 4 - From the place to the planning grid
#
# `build(res)` runs the first four steps of the pipeline for one cell size:
#
# 1. **Physical map:** get the building outlines and heights (`maps.load_map`).
# 2. **Occupancy grid:** the same call turns them into the array `raw` (1 = building).
# 3. **Configuration space:** `maps.inflate` grows the buildings by the safety distance.
#    The planners use this grid, called `cspace`.
# 4. **Start and goal:** `maps.nearest_pad` moves the wanted points to the nearest place
#    with open sky from the ground up to the flight altitude and with free room around it.
#
# It is a function because the resolution study at the end calls it again with other
# cell sizes.

# %%
def build(res):
    """Steps 1 to 4 for one cell size.
    Returns raw grid, planning grid, map information, start cell, goal cell."""
    raw, meta = maps.load_map(MAP, res, CEILING, CITY, LAT, LON, DIST, OSM_FILE)   # steps 1, 2
    cspace = maps.inflate(raw, SAFETY / res)                    # step 3
    size_x, size_y = raw.shape[0] * res, raw.shape[1] * res     # size of the map in metres
    sx, sy = START or (0.03 * size_x, 0.05 * size_y)            # default: south-west corner area
    gx, gy = GOAL or (0.97 * size_x, 0.95 * size_y)             # default: north-east corner area
    k = min(int(ALT / res), raw.shape[2] - 1)                   # the layer of the flight altitude
    start = maps.nearest_pad(cspace, int(sx / res), int(sy / res), k)   # step 4
    goal = maps.nearest_pad(cspace, int(gx / res), int(gy / res), k)
    return raw, cspace, meta, start, goal


raw, cspace, meta, start, goal = build(RES)
straight = np.linalg.norm(np.subtract(start, goal)) * RES
print(f"map '{tag}': {meta['buildings']} buildings")
print(f"grid {raw.shape} = {raw.size} cells of {RES:g} m")
print(f"blocked cells: {100 * raw.mean():.1f} % in the occupancy grid, "
      f"{100 * cspace.mean():.1f} % in the configuration space")
print(f"start cell {start}, goal cell {goal}, straight-line distance {straight:.0f} m")
np.savez_compressed(f"out/{tag}_grid.npz", raw=raw, cspace=cspace, res=RES, start=start,
                    goal=goal, xmin=meta["xmin"], ymin=meta["ymin"])    # keep the grids

# %% [markdown]
# ### The map, the occupancy grid and the configuration space
#
# - **Left:** building heights seen from above.
# - **Middle:** one layer of the occupancy grid, at the flight altitude. Black = building.
# - **Right:** the same layer of the configuration space. Grey = cells added by `inflate`.
#   The drone, treated as a point, may fly only in the white cells.

# %%
plot_map(raw, cspace, start[2], f"out/{tag}_map.png", tag, RES)

# %% [markdown]
# ## Step 5 - Run every planner
#
# `SETTINGS` gives the parameters of the sampling planners, in cells
# (`step = 3` cells is 30 m when `RES = 10`).
#
# Each planner searches the grid `cspace`. Its paths are measured against `raw`, the real
# buildings. Lengths and clearances are in metres because `res=RES` is passed.
#
# A random planner runs `TRIALS` times with different seeds. A search planner always
# returns the same path; it runs 3 times so that its time is not measured only once.
# The reported time is the median of the runs.

# %%
SETTINGS = {"RRT": {"step": 3, "max_iter": 8000},
            "RRT*": {"step": 3, "max_iter": 4000},
            "Informed RRT*": {"step": 3, "max_iter": 4000},
            "PRM": {"n_samples": 1500, "k": 12}}
results = []
for name in P.PLANNERS:
    print("  running", name, flush=True)
    trials = TRIALS if name in P.RANDOM else 3       # search planners: 3 runs for the time
    results.append(evaluate(name, cspace, raw, start, goal, trials=trials, res=RES,
                            **SETTINGS.get(name, {})))
save_table(results, f"out/{tag}_table.csv")
if all(r["path"] is None for r in results):
    print("\nNo planner found a path: the configuration space is closed between start and goal.")
    print("Use a smaller RES or a higher CEILING, then run all cells again.")
    print("(A smaller SAFETY helps only when SAFETY is larger than RES.)")

# %% [markdown]
# **How to read the table**
#
# - `succ %` below 100 for RRT, RRT* or PRM means that some runs found no path.
#   Random planners have trouble with narrow passages. That is a result, not an error.
# - `clear` is the smallest distance between a path and a real building, in metres.
#   It must be at least `SAFETY`.
#
# ### The paths
#
# In the view from above a path may cross a grey building. That is not a collision:
# the path is flying **over** it. The altitude profile below shows this.

# %%
plot_paths(raw, results, start, goal, f"out/{tag}_paths.png",
           f"{tag}: cell {RES:g} m, safety {SAFETY:g} m", city=True)

# %%
plot_profile(raw, results, RES, f"out/{tag}_profile.png", f"{tag}: altitude along each path")

# %% [markdown]
# ### The comparison

# %%
bar_charts(results, f"out/{tag}_bars.png", f"{tag}: all planners")

# %% [markdown]
# ## Step 6 - Waypoints
#
# A path is a list of points in cell units. A waypoint is the same point in metres:
#
# $$x = x_{min} + p_x \cdot r \qquad y = y_{min} + p_y \cdot r \qquad z = p_z \cdot r$$
#
# - $p_x, p_y, p_z$ = the point in cell units;
# - $r$ = cell size in metres;
# - $x_{min}, y_{min}$ = the south-west corner of the map in metres.
#
# For an OpenStreetMap map the file also contains latitude and longitude, which is what
# a flight controller needs. The file holds the typical path of every planner.

# %%
to_latlon = None
if meta["crs"] is not None:                     # an OSM map knows where it is on Earth
    from pyproj import Transformer
    to_latlon = Transformer.from_crs(meta["crs"], "EPSG:4326", always_xy=True)
with open(f"out/{tag}_waypoints.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["planner", "index", "x_m", "y_m", "alt_m"] + (["lat", "lon"] if to_latlon else []))
    for r in results:
        if r["path"] is None:
            continue
        for n, p in enumerate(r["path"]):
            # cell units -> metres
            x, y, alt = meta["xmin"] + p[0] * RES, meta["ymin"] + p[1] * RES, p[2] * RES
            row = [r["planner"], n, round(x, 2), round(y, 2), round(alt, 2)]
            if to_latlon:
                lon, lat = to_latlon.transform(x, y)             # metres -> degrees
                row += [round(lat, 7), round(lon, 7)]
            w.writerow(row)
print(f"saved out/{tag}_waypoints.csv")
for r in results:
    if r["planner"] == "Theta*" and r["path"] is not None:
        print("\nwaypoints of the Theta* path:")
        for n, p in enumerate(r["path"]):
            print(f"  {n}:  x = {meta['xmin'] + p[0] * RES:8.1f} m   "
                  f"y = {meta['ymin'] + p[1] * RES:8.1f} m   altitude = {p[2] * RES:5.1f} m")

# %% [markdown]
# ## Resolution study
#
# The same city is built again with cells twice as large and half as large, and A* plans
# on each grid between the same two places. (If a place is blocked in a coarser grid, the
# nearest free cell is used. The column `straight m` shows the straight-line distance
# between the two cells that were really used.)
# **What to look for:** smaller cells give a shorter path, because coarse cells block more
# air than the buildings really fill. But the number of cells grows by 8 each time, and
# so does the work.
# A grid above about 1.5 million cells is skipped, because plain Python is too slow for it.
# A length of `nan` means that no path exists at that cell size: the coarse cells have
# closed the way.

# %%
start_m = (np.array(start) + 0.5) * RES         # start and goal of the main run, in metres
goal_m = (np.array(goal) + 0.5) * RES
print("  cell m   grid              cells  straight m  length m   time s   expanded")
rows = []
for r_ in (2 * RES, RES, RES / 2):
    cells = raw.size * (RES / r_) ** 3
    if cells > 1.5e6:
        print(f"  {r_:6.1f}   skipped: about {cells / 1e6:.1f} million cells")
        continue
    raw_, cspace_, _, _, _ = build(r_)
    # the same two places in this grid (the nearest free cell, if the place is blocked here)
    s_ = maps.nearest_free(cspace_, tuple(int(v) for v in start_m // r_))
    g_ = maps.nearest_free(cspace_, tuple(int(v) for v in goal_m // r_))
    straight_ = np.linalg.norm(np.subtract(s_, g_)) * r_
    path, st = P.astar(cspace_, s_, g_)          # one run; the time is only a rough number
    length = P.path_length(path) * r_ if path else float("nan")
    print(f"  {r_:6.1f}   {str(raw_.shape):16s} {raw_.size:7d} {straight_:10.0f} {length:9.1f} "
          f"{st['time']:8.2f} {st['nodes']:10d}")
    rows.append([r_, raw_.shape[0], raw_.shape[1], raw_.shape[2], raw_.size,
                 round(straight_, 1), round(length, 1), round(st["time"], 3), st["nodes"]])
with open(f"out/{tag}_resolution.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["cell_m", "nx", "ny", "nz", "cells", "straight_m", "length_m", "time_s",
                "expanded"])
    w.writerows(rows)
print(f"saved out/{tag}_resolution.csv")
print("Phase II finished. Open the folder out/ to see all figures and tables.")
