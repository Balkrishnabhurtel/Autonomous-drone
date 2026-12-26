"""planners.py  -  STEP 4 and 5 of the pipeline:
treat the grid as a graph and search it for a path.

Every planner is called the same way:      path, stats = planner(occ, start, goal, ...)
    occ     3-D occupancy grid (give it the INFLATED grid, so the drone keeps its distance)
    start   (i, j, k) start cell
    goal    (i, j, k) goal cell
    path    list of points (x, y, z) in CELL UNITS, from the centre of the start cell to
            the centre of the goal cell, or None when no path was found.
            metres = cell units * res
    stats   {"time": seconds, "nodes": amount of search work, "stored": nodes kept in memory}
A point (x, y, z) in cell units lies in cell (floor(x), floor(y), floor(z)).
The centre of cell (i, j, k) is the point (i + 0.5, j + 0.5, k + 0.5).
"""
import heapq
import math
import time
import numpy as np
from scipy.spatial import cKDTree


# ==================== small helpers
def centre(cell):
    """Centre point of a cell, e.g. (3, 5, 2) -> (3.5, 5.5, 2.5)."""
    return (cell[0] + 0.5, cell[1] + 0.5, cell[2] + 0.5)


def line_free(occ, a, b):
    """Collision check for a straight flight from point a to point b (cell units).
    Walks through every cell the segment crosses, in order.
    True = all of them are free and inside the map.
    Touching only the corner or the edge of a blocked cell is allowed; entering it is not."""
    nx, ny, nz = occ.shape
    cell = [math.floor(a[0]), math.floor(a[1]), math.floor(a[2])]    # the cell that contains a
    last = [math.floor(b[0]), math.floor(b[1]), math.floor(b[2])]    # the cell that contains b
    step = [0, 0, 0]                            # +1 or -1: direction of travel along each axis
    # t runs from 0 (at a) to 1 (at b)
    t_wall = [math.inf, math.inf, math.inf]     # t at which we hit the next wall on each axis
    t_cell = [math.inf, math.inf, math.inf]     # how much t it takes to cross one whole cell
    for ax in range(3):                         # prepare x, y and z in the same way
        d = b[ax] - a[ax]                       # distance travelled along this axis
        if last[ax] != cell[ax]:                # we will cross at least one wall on this axis
            step[ax] = 1 if d > 0 else -1
            first_wall = cell[ax] + (1 if d > 0 else 0)   # the first wall in our direction
            t_wall[ax] = (first_wall - a[ax]) / d
            t_cell[ax] = 1.0 / abs(d)
    while True:
        i, j, k = cell
        if not (0 <= i < nx and 0 <= j < ny and 0 <= k < nz) or occ[i, j, k]:
            return False                        # outside the map, or inside an obstacle
        if cell == last:
            return True                         # reached the cell of b without hitting anything
        t = min(t_wall)                         # the nearest wall, whichever axis it is on
        for ax in range(3):
            if t_wall[ax] <= t + 1e-12:         # cross this wall now (two at once = an edge)
                cell[ax] += step[ax]            # step into the next cell
                if cell[ax] != last[ax]:
                    t_wall[ax] += t_cell[ax]    # the next wall on this axis
                else:
                    t_wall[ax] = math.inf       # no wall left to cross on this axis


def path_length(path):
    """Total length of a path (cell units): the sum of the lengths of its straight pieces."""
    p = np.asarray(path, float)
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def path_turning(path):
    """Sum of all turning angles in degrees.  A straight line gives 0.  Smaller = smoother."""
    v = np.diff(np.asarray(path, float), axis=0)         # direction vectors of the pieces
    v = v[np.linalg.norm(v, axis=1) > 1e-9]              # drop pieces of zero length
    if len(v) < 2:
        return 0.0
    u = v / np.linalg.norm(v, axis=1)[:, None]           # unit vectors
    cos = np.clip((u[:-1] * u[1:]).sum(axis=1), -1, 1)   # cosine of the angle at each corner
    return float(np.degrees(np.arccos(cos)).sum())


def points_along(path, spacing=0.2):
    """Points every `spacing` cells along the path."""
    p = np.asarray(path, float)
    out = [p[:1]]
    for a, b in zip(p[:-1], p[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / spacing)))
        out.append(a + np.linspace(0, 1, n + 1)[1:, None] * (b - a))
    return np.vstack(out)


def path_clearance(occ_raw, path):
    """Smallest distance (cell units) between the path and any obstacle cube of the
    ORIGINAL (not inflated) map."""
    obstacles = np.argwhere(occ_raw == 1) + 0.5          # centres of all obstacle cells
    if len(obstacles) == 0:
        return math.inf
    pts = points_along(path)                             # many points on the path
    k = min(32, len(obstacles))
    _, idx = cKDTree(obstacles).query(pts, k=k)          # the 32 nearest obstacle cells of each
    idx = np.reshape(idx, (len(pts), k))
    # distance to each cube along x, y, z (a cube reaches 0.5 from its centre on each side)
    gap = np.abs(pts[:, None, :] - obstacles[idx]) - 0.5
    dist = np.linalg.norm(np.maximum(gap, 0.0), axis=2)  # exact distance from a point to a cube
    return float(dist.min())


def shortcut(occ, path, tries=200, seed=0):
    """Path smoothing: pick two waypoints at random; if the straight line between them
    is free, drop everything between them."""
    rng = np.random.default_rng(seed)
    path = list(path)
    for _ in range(tries):
        if len(path) < 3:
            break
        i, j = sorted(rng.integers(0, len(path), 2))     # two random positions, i <= j
        if j - i >= 2 and line_free(occ, path[i], path[j]):
            path = path[:i + 1] + path[j:]               # keep 0..i and j..end
    return path


# ==================== search planners
def grid_search(occ, start, goal, w=1.0, conn=26, theta=False):
    """One function, four algorithms.
        w = 0      Dijkstra
        w = 1      A*
        w > 1      Weighted A*
        theta=True Theta* (any-angle A*)
    conn = 26: the drone may step to all 26 neighbour cells
    conn = 6 : only up / down / left / right / forward / back"""
    t0 = time.perf_counter()
    nx, ny, nz = occ.shape
    if occ[start] or occ[goal]:                 # a blocked start or goal cell: no path
        return None, {"time": 0.0, "nodes": 0, "stored": 0}
    blocked = occ.tolist()                      # plain Python lists: fast one-cell look-ups

    moves = []                                  # the allowed steps (dx, dy, dz) and their cost
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                changed = abs(dx) + abs(dy) + abs(dz)    # how many coordinates change: 1, 2, 3
                if changed == 0 or (conn == 6 and changed > 1):
                    continue                    # (0,0,0) is no move; conn 6 forbids diagonals
                # cost = length of the step: 1, 1.41 or 1.73 cells
                moves.append((dx, dy, dz, math.sqrt(changed)))

    def h(c):                                   # heuristic: straight-line distance to the goal
        return math.dist(c, goal)

    g = {start: 0.0}                            # g[c] = cost of the best known path start -> c
    parent = {start: start}                     # parent[c] = the cell we came from on that path
    closed = set()                              # cells that are finished (already expanded)
    open_heap = [(w * h(start), start)]         # waiting list, smallest  f = g + w*h  first
    while open_heap:
        f, c = heapq.heappop(open_heap)         # take the most promising cell
        if c in closed:
            continue                            # an old copy of a cell that is already finished
        closed.add(c)
        if c == goal:
            break                               # the goal is finished: its best path is known
        for dx, dy, dz, cost in moves:          # look at every neighbour n of c
            n = (c[0] + dx, c[1] + dy, c[2] + dz)
            if not (0 <= n[0] < nx and 0 <= n[1] < ny and 0 <= n[2] < nz):
                continue                        # outside the map
            if blocked[n[0]][n[1]][n[2]] or n in closed:
                continue                        # obstacle, or already finished
            p = parent[c]
            if theta and line_free(occ, centre(p), centre(n)):
                # Theta*: n can see the parent of c -> skip c, fly straight from p to n
                new_parent, new_g = p, g[p] + math.dist(p, n)
            else:
                # plain A*: come from c
                new_parent, new_g = c, g[c] + cost
            if new_g < g.get(n, math.inf):      # cheaper than what we knew for n?
                g[n] = new_g
                parent[n] = new_parent
                heapq.heappush(open_heap, (new_g + w * h(n), n))
    stats = {"time": time.perf_counter() - t0, "nodes": len(closed), "stored": len(g)}
    if goal not in closed:
        return None, stats                      # the waiting list ran empty: no path exists
    cells = [goal]                              # walk back from the goal through the parents
    while cells[-1] != start:
        cells.append(parent[cells[-1]])
    return [centre(c) for c in reversed(cells)], stats   # start -> goal, as cell centres


def dijkstra(occ, start, goal):
    return grid_search(occ, start, goal, w=0.0)


def astar(occ, start, goal):
    return grid_search(occ, start, goal, w=1.0)


def weighted_astar(occ, start, goal, w=2.0):
    return grid_search(occ, start, goal, w=w)


def theta_star(occ, start, goal):
    return grid_search(occ, start, goal, w=1.0, theta=True)


# ==================== sampling planners
def rrt(occ, start, goal, step=3.0, goal_bias=0.1, max_iter=5000, star=False, radius=None,
        informed=False, seed=0):
    """star=False               RRT  (stops at the first path)
    star=True                RRT* (keeps improving until max_iter)
    star=True, informed=True Informed RRT* (after the first path, samples only where a
                             shorter path can be)"""
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)           # same seed -> same random numbers -> same result
    S, G = np.array(centre(start)), np.array(centre(goal))
    size = np.array(occ.shape, float)           # the map is the box from (0, 0, 0) to size
    radius = radius or 2.5 * step               # RRT*: how far to look for neighbours
    c_min = float(np.linalg.norm(G - S))        # straight-line distance: no path is shorter
    if c_min < 1e-9:
        return [tuple(S)], {"time": 0.0, "nodes": 1, "stored": 1}
    # the three axes of the "informed" ellipsoid:
    # a1 points from start to goal, a2 and a3 are perpendicular to it
    a1 = (G - S) / c_min
    helper = np.array([0.0, 0.0, 1.0]) if abs(a1[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    a2 = np.cross(a1, helper)
    a2 /= np.linalg.norm(a2)
    a3 = np.cross(a1, a2)
    axes = np.column_stack([a1, a2, a3])

    nodes = np.empty((max_iter + 1, 3))         # positions of the tree nodes
    nodes[0] = S                                # node 0 is the start
    parent = [-1]                               # parent[i] = the node that node i hangs on
    cost = [0.0]                                # cost[i] = path length from the start to node i
    n = 1                                       # number of nodes in the tree
    goal_nodes = []                             # nodes from which the goal is reached directly
    best = math.inf                             # length of the best path found so far
    for _ in range(max_iter):
        # 1. choose a target point q
        if rng.random() < goal_bias:
            q = G                               # sometimes aim straight at the goal
        elif informed and best < math.inf:
            r = math.sqrt(max(best ** 2 - c_min ** 2, 1e-9)) / 2    # short half-axis
            for _try in range(50):              # draw until the point is inside the map
                ball = rng.normal(size=3)
                ball *= rng.random() ** (1 / 3) / np.linalg.norm(ball)   # point in a unit ball
                q = (S + G) / 2 + axes @ (ball * [best / 2, r, r])       # stretch, rotate, move
                if (q >= 0).all() and (q < size).all():
                    break
            else:
                q = rng.uniform(0, size)
        else:
            q = rng.uniform(0, size)            # a uniform random point in the map
        # 2. nearest node of the tree
        d = np.linalg.norm(nodes[:n] - q, axis=1)
        i = int(np.argmin(d))
        if d[i] < 1e-9:
            continue
        # 3. take one step from that node towards q
        new = nodes[i] + (q - nodes[i]) * min(1.0, step / d[i])
        # 4. keep the step only if it is collision free
        if not line_free(occ, nodes[i], new):
            continue
        p, c = i, cost[i] + float(np.linalg.norm(new - nodes[i]))
        if star:
            # RRT*: among the nodes nearby, choose the parent that gives the lowest cost
            d_new = np.linalg.norm(nodes[:n] - new, axis=1)
            near = np.where(d_new <= radius)[0]
            for j in near:
                if cost[j] + d_new[j] < c and line_free(occ, nodes[j], new):
                    p, c = int(j), cost[j] + float(d_new[j])
        nodes[n] = new
        parent.append(p)
        cost.append(c)
        if star:
            # RRT* "rewire": is the new node a better parent for its neighbours?
            for j in near:
                if c + d_new[j] < cost[j] and line_free(occ, new, nodes[j]):
                    parent[j] = n
                    cost[j] = c + float(d_new[j])
        # 5. can the goal be reached from the new node?
        d_goal = float(np.linalg.norm(new - G))
        if d_goal <= step and line_free(occ, new, G):
            goal_nodes.append(n)
            best = min(best, c + d_goal)
            if not star:
                n += 1
                break                           # plain RRT: the first path is the answer
        n += 1
    stats = {"time": time.perf_counter() - t0, "nodes": n, "stored": n}
    if not goal_nodes:
        return None, stats

    def walk_back(i):                           # follow the parents from node i to the start
        pts = [tuple(float(v) for v in G)]
        while i != -1:
            pt = tuple(float(v) for v in nodes[i])
            if pt != pts[-1]:
                pts.append(pt)
            i = parent[i]
        return pts[::-1]

    paths = [walk_back(i) for i in goal_nodes]
    return min(paths, key=path_length), stats   # the shortest path that reaches the goal


def rrt_star(occ, start, goal, **kw):
    return rrt(occ, start, goal, star=True, **kw)


def informed_rrt_star(occ, start, goal, **kw):
    return rrt(occ, start, goal, star=True, informed=True, **kw)


# ==================== roadmap planner
def prm(occ, start, goal, n_samples=800, k=10, seed=0):
    """Probabilistic Roadmap: random free points, each joined to its k nearest neighbours,
    then A* on that graph."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    size = np.array(occ.shape, float)
    if not (occ == 0).any():                    # a map without any free cell: no path
        return None, {"time": 0.0, "nodes": 0, "stored": 0}
    pts = [np.array(centre(start)), np.array(centre(goal))]   # node 0 = start, node 1 = goal
    while len(pts) < n_samples + 2:             # 1. draw points until n_samples are in free cells
        q = rng.uniform(0, size)
        if occ[int(q[0]), int(q[1]), int(q[2])] == 0:
            pts.append(q)
    pts = np.array(pts)
    k = min(k, len(pts) - 1)
    _, nearest = cKDTree(pts).query(pts, k=k + 1)   # 2. k nearest points of each (+1: itself)
    edges = {i: [] for i in range(len(pts))}    # edges[i] = list of (neighbour, distance)
    tried = set()
    for i in range(len(pts)):                   # 3. join neighbours if the line is free
        for j in nearest[i, 1:]:
            pair = (min(i, int(j)), max(i, int(j)))
            if pair in tried:
                continue
            tried.add(pair)
            if line_free(occ, pts[pair[0]], pts[pair[1]]):
                d = float(np.linalg.norm(pts[pair[0]] - pts[pair[1]]))
                edges[pair[0]].append((pair[1], d))
                edges[pair[1]].append((pair[0], d))
    n_edges = sum(len(e) for e in edges.values()) // 2
    g = {0: 0.0}                                # 4. A* on the roadmap from node 0 to node 1
    parent = {}
    closed = set()
    open_heap = [(0.0, 0)]
    while open_heap:
        f, c = heapq.heappop(open_heap)
        if c in closed:
            continue
        closed.add(c)
        if c == 1:
            break
        for j, d in edges[c]:
            if g[c] + d < g.get(j, math.inf):
                g[j] = g[c] + d
                parent[j] = c
                heapq.heappush(open_heap, (g[j] + float(np.linalg.norm(pts[j] - pts[1])), j))
    stats = {"time": time.perf_counter() - t0, "nodes": len(pts), "stored": len(pts) + n_edges}
    if 1 not in closed:
        return None, stats                      # the roadmap does not connect start and goal
    order = [1]
    while order[-1] != 0:
        order.append(parent[order[-1]])
    return [tuple(float(v) for v in pts[i]) for i in reversed(order)], stats


# ==================== the list used by the experiments
PLANNERS = {
    "Dijkstra":       dijkstra,
    "A*":             astar,
    "Weighted A*":    weighted_astar,
    "Theta*":         theta_star,
    "RRT":            rrt,
    "RRT*":           rrt_star,
    "Informed RRT*":  informed_rrt_star,
    "PRM":            prm,
}
# planners that use random numbers: they are run several times
RANDOM = {"RRT", "RRT*", "Informed RRT*", "PRM"}
