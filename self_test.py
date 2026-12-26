"""self_test.py - checks that the code is correct by comparing it with independent calculations.
   Run:  python self_test.py        (takes about one minute; the last line must say ALL TESTS PASSED)"""
import itertools
import math
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra as scipy_dijkstra
import maps
import planners as P

rng = np.random.default_rng(0)


def random_grid(shape=(12, 10, 6), fill=0.25):
    occ = (rng.random(shape) < fill).astype(np.uint8)
    return occ


def free_cell(occ):
    cells = np.argwhere(occ == 0)
    return tuple(int(v) for v in cells[rng.integers(len(cells))])


# ----------------------------------------------------------------------------- 1. line_free against a second exact method
def line_free_reference(occ, a, b):
    """Independent method: find every wall crossing, test the middle point of every piece."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    t = [0.0, 1.0]
    for ax in range(3):
        if a[ax] != b[ax]:
            lo, hi = min(a[ax], b[ax]), max(a[ax], b[ax])
            walls = np.arange(math.floor(lo) + 1, math.ceil(hi))
            t.extend((walls - a[ax]) / (b[ax] - a[ax]))
    t = np.unique(t)
    t = t[np.concatenate([[True], np.diff(t) > 1e-9])]     # merge crossings that coincide (edge or corner)
    mid = (t[:-1] + t[1:]) / 2
    cells = np.floor(a + mid[:, None] * (b - a)).astype(int)
    if (cells < 0).any() or (cells >= occ.shape).any():
        return False
    return not occ[cells[:, 0], cells[:, 1], cells[:, 2]].any()


n_checked = 0
for _ in range(40):
    occ = random_grid(fill=0.15)
    size = np.array(occ.shape, float)
    for _ in range(500):
        a, b = rng.uniform(0, size), rng.uniform(0, size)
        assert P.line_free(occ, a, b) == line_free_reference(occ, a, b), (a, b)
        n_checked += 1
print(f"1. line_free agrees with the reference method on {n_checked} random segments")


# ----------------------------------------------------------------------------- 2. A* / Dijkstra cost against scipy's shortest path
def scipy_cost(occ, start, goal, conn):
    """Build the whole grid graph explicitly and let scipy solve it."""
    shape = occ.shape
    idx = np.arange(occ.size).reshape(shape)
    rows, cols, costs = [], [], []
    for d in itertools.product((-1, 0, 1), repeat=3):
        changed = sum(map(abs, d))
        if changed == 0 or (conn == 6 and changed > 1):
            continue
        src = [slice(max(0, -d[a]), shape[a] - max(0, d[a])) for a in range(3)]
        dst = [slice(max(0, d[a]), shape[a] - max(0, -d[a])) for a in range(3)]
        ok = (occ[tuple(src)] == 0) & (occ[tuple(dst)] == 0)
        rows.append(idx[tuple(src)][ok]); cols.append(idx[tuple(dst)][ok])
        costs.append(np.full(ok.sum(), math.sqrt(changed)))
    graph = coo_matrix((np.concatenate(costs), (np.concatenate(rows), np.concatenate(cols))), shape=(occ.size, occ.size))
    return scipy_dijkstra(graph.tocsr(), indices=idx[start])[idx[goal]]


n_found = n_none = 0
for trial in range(60):
    occ = random_grid(fill=0.25 if trial % 2 else 0.72)      # every second map is so full that many goals are unreachable
    s, g = free_cell(occ), free_cell(occ)
    for conn in (6, 26):
        ref = scipy_cost(occ, s, g, conn)
        for w in (0.0, 1.0):
            path, st = P.grid_search(occ, s, g, w=w, conn=conn)
            if np.isinf(ref):
                assert path is None
                n_none += 1
            else:
                assert path is not None and abs(P.path_length(path) - ref) < 1e-9, (P.path_length(path), ref)
                n_found += 1
        path, _ = P.grid_search(occ, s, g, w=2.0, conn=conn)             # weighted A*: at most 2 x optimal
        if not np.isinf(ref):
            assert ref - 1e-9 <= P.path_length(path) <= 2.0 * ref + 1e-9
print(f"2. Dijkstra and A* give the same cost as scipy ({n_found} paths, {n_none} correct 'no path' answers); Weighted A* within its bound")


# ----------------------------------------------------------------------------- 3. every planner returns a valid, collision-free path
def check_path(occ, path, s, g):
    assert np.allclose(path[0], P.centre(s)) and np.allclose(path[-1], P.centre(g))
    for a, b in zip(path[:-1], path[1:]):
        assert P.line_free(occ, a, b) and line_free_reference(occ, a, b)


n_paths = 0
for trial in range(12):
    occ = random_grid(shape=(20, 20, 8), fill=0.12)
    s, g = free_cell(occ), free_cell(occ)
    reachable = P.astar(occ, s, g)[0] is not None
    for name, planner in P.PLANNERS.items():
        kw = {"seed": trial} if name in P.RANDOM else {}
        if name in ("RRT*", "Informed RRT*"):
            kw["max_iter"] = 800
        path, st = planner(occ, s, g, **kw)
        if path is None:
            assert (not reachable) or name in P.RANDOM, name            # search planners must find a path if one exists
            continue
        assert reachable
        check_path(occ, path, s, g)
        smooth = P.shortcut(occ, path)
        check_path(occ, smooth, s, g)
        assert P.path_length(smooth) <= P.path_length(path) + 1e-9
        n_paths += 1
sealed = np.zeros((12, 8, 5), np.uint8)
sealed[6, :, :] = 1                                      # a wall with no opening: the goal cannot be reached
for name, planner in P.PLANNERS.items():
    kw = {"max_iter": 500} if "RRT" in name else {}
    assert planner(sealed, (2, 2, 2), (10, 2, 2), **kw)[0] is None, name
print(f"3. {n_paths} paths from all 8 planners (and their smoothed versions) are collision free and join start to goal; a sealed goal gives 'no path' from every planner")


# ----------------------------------------------------------------------------- 4. inflate against its definition
def cube_gap(c1, c2):
    """Empty distance between two unit cubes given by their cell numbers."""
    return math.sqrt(sum(max(abs(a - b) - 1, 0) ** 2 for a, b in zip(c1, c2)))


for margin in (0.5, 1.0, 1.5, 2.0, 2.5):
    occ = random_grid(shape=(9, 8, 6), fill=0.04)
    got = maps.inflate(occ, margin)
    obstacles = [tuple(c) for c in np.argwhere(occ == 1)]
    for c in itertools.product(*(range(n) for n in occ.shape)):
        want = int(any(cube_gap(c, o) < margin for o in obstacles))
        assert got[c] == want, (c, margin)
assert (maps.inflate(occ, 0) == occ).all()
print("4. inflate matches the definition 'gap to the nearest obstacle cube < margin' on every cell")

# ----------------------------------------------------------------------------- 5. clearance metric against brute force
for trial in range(10):
    occ = random_grid(shape=(10, 10, 6), fill=0.05)
    s, g = free_cell(occ), free_cell(occ)
    path, _ = P.astar(occ, s, g)
    if path is None:
        continue
    pts = P.points_along(path)
    cubes = np.argwhere(occ == 1) + 0.5
    brute = min(np.linalg.norm(np.maximum(np.abs(p - cubes) - 0.5, 0), axis=1).min() for p in pts)
    assert abs(P.path_clearance(occ, path) - brute) < 1e-9
print("5. path_clearance equals the brute-force distance to the nearest obstacle cube")

# ----------------------------------------------------------------------------- 6. the safety guarantee: plan in the inflated grid, measure in the original grid
n_paths = 0
for trial in range(10):
    raw = random_grid(shape=(24, 24, 10), fill=0.03)
    for margin in (0.5, 1.0, 2.0):
        occ = maps.inflate(raw, margin)
        if (occ == 0).sum() < 10:
            continue
        s, g = free_cell(occ), free_cell(occ)
        for name, planner in P.PLANNERS.items():
            kw = {"seed": trial} if name in P.RANDOM else {}
            if name in ("RRT*", "Informed RRT*"):
                kw["max_iter"] = 600
            path, _ = planner(occ, s, g, **kw)
            if path is None:
                continue
            assert P.path_clearance(raw, path) >= margin - 1e-9, (name, margin, P.path_clearance(raw, path))
            n_paths += 1
print(f"6. safety guarantee holds: {n_paths} paths planned in the inflated grid all keep at least the margin from the real obstacles")

# ----------------------------------------------------------------------------- 7. footprints_to_grid and the map helpers
occ = maps.footprints_to_grid([([[10, 10], [30, 10], [30, 20], [10, 20]], 25)], 0, 0, 60, 40, 10, 50)
assert occ.shape == (6, 4, 5)
want = np.zeros((6, 4, 5), np.uint8)
want[1:3, 1:2, :3] = 1                                   # x 10..30 m -> cells 1, 2;  y 10..20 m -> cell 1;  25 m high -> 3 cells
assert (occ == want).all(), occ[:, :, 0].T
occ = maps.footprints_to_grid([([[12, 3], [13, 3], [13, 37], [12, 37]], 10)], 0, 0, 60, 40, 10, 50)   # a 1 m thin wall
assert occ[1, :, 0].all() and occ.sum() == 4             # not lost although no cell centre is inside it


def overlap_area(poly, x0, y0, x1, y1):
    """Area of the part of a polygon that lies inside the box x0..x1, y0..y1
    (Sutherland-Hodgman clipping: an independent method, not used by maps.py)."""
    pts = [tuple(p) for p in poly]
    for axis, bound, keep_above in ((0, x0, True), (0, x1, False), (1, y0, True), (1, y1, False)):
        out = []
        for p, q in zip(pts, pts[1:] + pts[:1]):
            p_in = p[axis] >= bound if keep_above else p[axis] <= bound
            q_in = q[axis] >= bound if keep_above else q[axis] <= bound
            if p_in != q_in:
                t = (bound - p[axis]) / (q[axis] - p[axis])
                out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
            if q_in:
                out.append(q)
        pts = out
        if not pts:
            return 0.0
    x, y = np.array(pts).T
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


n_cells = 0
for trial in range(150):                                 # random outlines, convex and not convex
    res = float(rng.choice([2.5, 5.0, 10.0]))
    angles = np.sort(rng.uniform(0, 2 * np.pi, rng.integers(3, 8)))
    radius = rng.uniform(4, 28, len(angles)) if trial % 2 else rng.uniform(4, 28)
    poly = np.column_stack([30 + radius * np.cos(angles), 30 + radius * np.sin(angles)])
    occ = maps.footprints_to_grid([(poly, 5.0)], 0, 0, 60, 60, res, 10)
    for i in range(occ.shape[0]):
        for j in range(occ.shape[1]):
            area = overlap_area(poly, i * res, j * res, (i + 1) * res, (j + 1) * res)
            if area > 1e-6 * res * res:                  # the building reaches into this cell
                assert occ[i, j, 0] == 1, ("missed cell", trial, i, j, area)
                n_cells += 1
            elif area < 1e-12 * res * res:               # the building does not touch this cell
                assert occ[i, j, 0] == 0, ("extra cell", trial, i, j)
occ, s, g = maps.toy_wall()
assert occ[s] == 0 and occ[g] == 0 and occ.sum() == 2 * 30 * 15 - 2 * 5 * 4
assert maps.nearest_free(occ, (14, 3, 3))[0] in (13, 16)
pad = maps.nearest_pad(occ, 14, 3, 5, room=0)            # room 0: the open column next to the wall
assert pad[0] in (13, 16) and not occ[pad[0], pad[1], :6].any()
pad = maps.nearest_pad(occ, 14, 3, 5)                    # default room 2: more than 2 cells away from the wall
assert pad[0] in (11, 18) and not occ[pad[0] - 2:pad[0] + 3, max(pad[1] - 2, 0):pad[1] + 3, :6].any()
assert maps.nearest_pad(np.zeros((4, 4, 3), np.uint8), 9, 1, 2) == (3, 1, 2)       # an empty map: only clipped
crowded = np.ones((5, 5, 2), np.uint8)
crowded[4, 4, :] = 0                                     # one single open column, no room around it
assert maps.nearest_pad(crowded, 0, 0, 1) == (4, 4, 1)   # ... is still accepted
city, meta = maps.synthetic_city()
assert city.shape == (100, 100, 12) and meta["res"] == 10
blocked_start = np.zeros((6, 6, 3), np.uint8)
blocked_start[1, 1, 1] = 1                               # the start cell itself is an obstacle
for name, planner in P.PLANNERS.items():
    kw = {"max_iter": 200} if name in ("RRT", "RRT*", "Informed RRT*") else {}
    assert planner(blocked_start, (1, 1, 1), (4, 4, 1), **kw)[0] is None, name
assert P.prm(np.ones((4, 4, 2), np.uint8), (0, 0, 0), (3, 3, 1))[0] is None      # no free cell at all
print(f"7. footprints_to_grid blocks exactly the cells a building reaches into ({n_cells} cells of "
      "150 random outlines checked by polygon clipping); toy maps, nearest_free, nearest_pad, the "
      "synthetic city and the blocked-start case behave as specified")

print("\nALL TESTS PASSED")
