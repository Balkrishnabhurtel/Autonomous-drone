"""maps.py  -  STEP 1, 2, 3 of the pipeline:
real place  ->  3-D occupancy grid  ->  configuration space.

The whole world is ONE numpy array:   occ[i, j, k]
    i = cell number along x (East)
    j = cell number along y (North)
    k = cell number along z (Up)
    occ[i, j, k] = 1   ->  this cube of air is blocked (a building is there)
    occ[i, j, k] = 0   ->  this cube of air is free
One cell is a cube with side `res` metres.
Cell (i, j, k) covers x from xmin + i*res to xmin + (i+1)*res, and the same for y and z.
"""
import os
import re
import urllib.request
import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt
from matplotlib.path import Path


# ==================== toy maps (Phase I)
def toy_wall():
    """Toy map 1: a room cut in two by a wall that has one window.
    Returns (occ, start_cell, goal_cell)."""
    occ = np.zeros((30, 30, 15), np.uint8)      # 30 x 30 x 15 cells, all free (0)
    occ[14:16, :, :] = 1                        # the wall: x cells 14 and 15, every y, every z
    occ[14:16, 20:25, 8:12] = 0                 # the window: reopen y cells 20..24, z cells 8..11
    return occ, (3, 5, 2), (26, 5, 2)           # start left of the wall, goal right of it


def toy_boxes(seed=1, n=70):
    """Toy map 2: a room with n random boxes.
    Returns (occ, start_cell, goal_cell)."""
    rng = np.random.default_rng(seed)           # fixed seed -> the same map every run
    occ = np.zeros((40, 40, 20), np.uint8)      # 40 x 40 x 20 cells, all free
    for _ in range(n):                          # repeat n times: place one box
        # corner cell of the box
        x, y, z = rng.integers(4, 34), rng.integers(0, 36), rng.integers(0, 14)
        # size of the box: 2 to 5 cells in each direction
        dx, dy, dz = rng.integers(2, 6, 3)
        occ[x:x + dx, y:y + dy, z:z + dz] = 1   # fill the box with 1
    occ[:4] = 0                                 # keep the first 4 layers along x empty (start)
    occ[36:] = 0                                # keep the last 4 layers along x empty (goal)
    return occ, (1, 20, 10), (38, 20, 10)


# ==================== outlines -> cells
def footprints_to_grid(buildings, xmin, ymin, xmax, ymax, res, zmax):
    """Approximate cell decomposition.
    buildings = list of (polygon, height)
        polygon = corner points [[x, y], [x, y], ...] in metres
        height  = metres
    The map covers x from xmin to xmax, y from ymin to ymax, z from 0 (ground) to zmax.
    Returns occ with 1 in every cell that a building occupies."""
    nx = int(np.ceil((xmax - xmin) / res))      # number of cells along x
    ny = int(np.ceil((ymax - ymin) / res))      # number of cells along y
    nz = int(np.ceil(zmax / res))               # number of cells along z
    occ = np.zeros((nx, ny, nz), np.uint8)      # start with free air everywhere
    for polygon, height in buildings:
        polygon = np.asarray(polygon, float)
        # how many cells high the building is (rounded up)
        k_top = min(nz, int(np.ceil(height / res)))

        # (a) every cell whose CENTRE is inside the outline
        # first and last cell of the box around the outline
        i0, j0 = np.floor((polygon.min(axis=0) - [xmin, ymin]) / res).astype(int)
        i1, j1 = np.floor((polygon.max(axis=0) - [xmin, ymin]) / res).astype(int)
        # keep that box inside the map
        i0, j0, i1, j1 = max(i0, 0), max(j0, 0), min(i1, nx - 1), min(j1, ny - 1)
        if i1 >= i0 and j1 >= j0:
            # all candidate cells (i, j) of the box, as two lists
            ii, jj = np.meshgrid(np.arange(i0, i1 + 1), np.arange(j0, j1 + 1), indexing="ij")
            ii, jj = ii.ravel(), jj.ravel()
            # the centre of each candidate cell in metres
            centres = np.column_stack([xmin + (ii + 0.5) * res, ymin + (jj + 0.5) * res])
            # True / False for each candidate: is its centre inside the outline?
            inside = Path(polygon).contains_points(centres)
            # fill those columns from the ground up to the roof
            occ[ii[inside], jj[inside], :k_top] = 1

        # (b) every cell that the OUTLINE itself passes through (thin buildings are not lost)
        for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):    # each edge a -> b
            # t runs from 0 (at a) to 1 (at b).  Collect every t at which the edge crosses
            # a grid line (a border between two cells).
            cuts = [0.0, 1.0]
            for axis, origin in ((0, xmin), (1, ymin)):            # borders along x, then along y
                if a[axis] != b[axis]:
                    lo, hi = sorted(((a[axis] - origin) / res, (b[axis] - origin) / res))
                    lines = origin + res * np.arange(np.ceil(lo), np.floor(hi) + 1)
                    cuts.extend((lines - a[axis]) / (b[axis] - a[axis]))
            cuts = np.unique(cuts)                                 # sorted, doubles removed
            # between two cuts the edge stays inside one cell:
            # the middle of each piece is a point in that cell
            pts = a + ((cuts[:-1] + cuts[1:]) / 2)[:, None] * (b - a)
            # move each point a hair towards the inside, so that a wall lying exactly on a
            # cell border counts for the inside cell
            pts = pts + (polygon.mean(axis=0) - pts) * 1e-9
            i = np.floor((pts[:, 0] - xmin) / res).astype(int)     # the cell under each point
            j = np.floor((pts[:, 1] - ymin) / res).astype(int)
            ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)         # ignore points outside the map
            occ[i[ok], j[ok], :k_top] = 1
    return occ


# ==================== map source 1: synthetic city
def synthetic_city(seed=3, size=1000, res=10, zmax=120, n=150):
    """An invented city: n random rectangular buildings on a size x size metre square.
    Works without internet.  Returns (occ, meta)."""
    rng = np.random.default_rng(seed)           # fixed seed -> the same city every run
    buildings = []
    for _ in range(n):
        # south-west corner of the building
        x, y = rng.uniform(80, size - 140), rng.uniform(0, size - 60)
        # width and depth: 30 to 90 m
        w, d = rng.uniform(30, 90, 2)
        # height: mostly low buildings, a few towers
        h = rng.choice([20, 40, 60, 100, 150], p=[0.30, 0.30, 0.20, 0.15, 0.05])
        # the 4 corners of the outline, and the height
        buildings.append(([[x, y], [x + w, y], [x + w, y + d], [x, y + d]], h))
    occ = footprints_to_grid(buildings, 0, 0, size, size, res, zmax)
    return occ, dict(res=res, xmin=0.0, ymin=0.0, crs=None, buildings=n)


# ==================== map source 2: colliders.csv
COLLIDERS_URL = ("https://raw.githubusercontent.com/udacity/FCND-Motion-Planning/"
                 "master/colliders.csv")


def colliders_city(path="colliders.csv", res=10, zmax=120):
    """Downtown San Francisco as 3,845 boxes (data file of the Udacity Flying Car course).
    Line 1 of the file: latitude and longitude of the origin.   Line 2: the column names.
    Every other line is one box: posX (north), posY (east), posZ (up) = its centre in
    metres, then halfSizeX, halfSizeY, halfSizeZ = half of its size in each direction.
    Returns (occ, meta)."""
    if not os.path.exists(path):
        # the file is not in this folder yet: fetch it once from the course repository
        print(f"{path} is not in this folder: downloading it once ...")
        try:
            urllib.request.urlretrieve(COLLIDERS_URL, path)
        except OSError:
            raise SystemExit(f"download failed: save this file by hand as {path}:\n{COLLIDERS_URL}")
    data = np.loadtxt(path, delimiter=",", skiprows=2)   # read the numbers, skip 2 header lines
    buildings = []
    for north, east, up, half_n, half_e, half_u in data:
        # the 4 corners of the box seen from above (x = east, y = north)
        outline = [[east - half_e, north - half_n], [east + half_e, north - half_n],
                   [east + half_e, north + half_n], [east - half_e, north + half_n]]
        # roof height = centre height + half height
        buildings.append((outline, up + half_u))
    xmin, xmax = (data[:, 1] - data[:, 4]).min(), (data[:, 1] + data[:, 4]).max()   # west, east
    ymin, ymax = (data[:, 0] - data[:, 3]).min(), (data[:, 0] + data[:, 3]).max()   # south, north
    occ = footprints_to_grid(buildings, xmin, ymin, xmax, ymax, res, zmax)
    return occ, dict(res=res, xmin=float(xmin), ymin=float(ymin), crs=None,
                     buildings=len(buildings))


# ==================== map source 3: OpenStreetMap
# name: (latitude, longitude) of the centre of the area.  Add your own places here.
CITIES = {
    "odu":        (36.8855, -76.3058),    # Old Dominion University campus, Norfolk, USA
    "kathmandu":  (27.6880,  85.3300),    # Buddhanagar / New Baneshwor area (approximate)
    "newyork":    (40.7484, -73.9857),    # Midtown Manhattan (Empire State Building)
    "chicago":    (41.8789, -87.6359),    # The Loop (Willis Tower)
    "washington": (38.8977, -77.0365),    # Downtown Washington DC (White House area)
    "london":     (51.5134,  -0.0890),    # City of London (Bank)
    "melbourne":  (-37.8136, 144.9631),   # Melbourne central business district
    "beijing":    (39.9087, 116.4605),    # Beijing central business district (approximate)
    "shanghai":   (31.2397, 121.4998),    # Lujiazui (Oriental Pearl Tower)
    "paris":      (48.8606,   2.3376),    # Louvre area
}


def tag_to_metres(text):
    """Read a number from an OSM tag:  '25' -> 25.0,   '25 m' -> 25.0,
    missing or unreadable -> None."""
    text = str(text).lower()
    if "ft" in text or "'" in text:             # written in feet: skip it
        return None
    found = re.match(r"\s*(\d+\.?\d*)", text)   # the first number in the text
    if not found:
        return None
    value = float(found.group(1))
    return value if value > 0 else None


def osm_city(lat=None, lon=None, dist=500, res=5, zmax=120, default_height=12.0,
             osm_file=None):
    """Real buildings from OpenStreetMap (OSM).
    Either download the square of half-size `dist` metres around (lat, lon),
    or read a .osm file that you exported by hand from openstreetmap.org.
    Returns (occ, meta)."""
    import osmnx as ox                          # pip install osmnx
    from pyproj import Transformer
    tags = {"building": True}                   # we want every object that has a 'building' tag
    if osm_file:
        g = ox.features_from_xml(osm_file, tags=tags)                # read the exported file
    else:
        g = ox.features_from_point((lat, lon), tags=tags, dist=dist)  # download from OSM
    # keep outlines (areas); drop points and lines
    g = g[g.geometry.geom_type.isin(["Polygon", "MultiPolygon"])]
    crs = g.estimate_utm_crs()                  # the metric map projection (UTM zone) of this place
    g = g.to_crs(crs)                           # latitude / longitude (degrees) -> x / y (metres)

    buildings = []
    source = {"height tag": 0, "levels tag": 0, "default": 0}   # where each height came from
    for _, row in g.iterrows():                 # one row = one building
        h = tag_to_metres(row.get("height"))    # 1st choice: the 'height' tag in metres
        if h is not None:
            source["height tag"] += 1
        else:
            levels = tag_to_metres(row.get("building:levels"))   # 2nd choice: floors x 3 m
            if levels is not None:
                h = 3.0 * levels
                source["levels tag"] += 1
            else:
                h = default_height              # 3rd choice: an assumed height
                source["default"] += 1
        # a building can consist of several separate outlines
        if row.geometry.geom_type == "MultiPolygon":
            parts = row.geometry.geoms
        else:
            parts = [row.geometry]
        for part in parts:
            buildings.append((np.array(part.exterior.coords)[:, :2], h))

    if osm_file:
        # a file: the map is the box around all its buildings
        xmin, ymin, xmax, ymax = g.total_bounds
    else:
        # a download: the map is the requested square around the centre
        to_metres = Transformer.from_crs("EPSG:4326", crs, always_xy=True)
        cx, cy = to_metres.transform(lon, lat)
        xmin, ymin, xmax, ymax = cx - dist, cy - dist, cx + dist, cy + dist
    print(f"OSM: {len(g)} buildings.  Height taken from: {source}")
    occ = footprints_to_grid(buildings, xmin, ymin, xmax, ymax, res, zmax)
    return occ, dict(res=res, xmin=float(xmin), ymin=float(ymin), crs=crs, buildings=len(g))


# ==================== one door for all map sources
def load_map(kind, res, ceiling, city=None, lat=None, lon=None, dist=500, osm_file=None):
    """kind = 'synthetic' | 'colliders' | 'osm'.   Returns (occ, meta)."""
    if kind == "synthetic":
        return synthetic_city(res=res, zmax=ceiling)
    if kind == "colliders":
        return colliders_city(res=res, zmax=ceiling)
    if kind == "osm":
        if city:
            lat, lon = CITIES[city]
        if osm_file is None and (lat is None or lon is None):
            raise SystemExit("for an OSM map give a city name, or lat and lon, or an osm_file")
        return osm_city(lat, lon, dist, res, ceiling, osm_file=osm_file)
    raise SystemExit(f"unknown map kind: {kind}")


# ==================== configuration space
def inflate(occ, margin):
    """Grow every obstacle by `margin` cells (may be a fraction, e.g. 0.5).
    A cell stays free only if the gap between it and the nearest obstacle cell
    is at least `margin`."""
    if margin <= 0:
        return occ.copy()                       # no safety margin: the map is unchanged
    # obstacle cells + every cell that touches an obstacle cell (side, edge or corner)
    touching = binary_dilation(occ.astype(bool), structure=np.ones((3, 3, 3), bool))
    # for every other cell: the empty distance (in cells) to the nearest obstacle cell
    gap = distance_transform_edt(~touching)
    # too close -> treat the cell as an obstacle
    return (gap < margin).astype(np.uint8)


def nearest_free(occ, cell):
    """Return `cell` if it is free, otherwise the closest free cell."""
    # first move the cell inside the map
    cell = tuple(int(np.clip(c, 0, n - 1)) for c, n in zip(cell, occ.shape))
    if occ[cell] == 0:
        return cell
    free = np.argwhere(occ == 0)                # list of all free cells
    best = free[np.argmin(((free - cell) ** 2).sum(axis=1))]     # the closest one
    return tuple(int(v) for v in best)


def nearest_pad(occ, i, j, k, room=2):
    """Take-off / landing place: the column closest to the wanted (i, j) that is free from
    the ground up to layer k and has free columns for more than `room` cells around it.
    The drone can then climb or descend vertically, and it does not start inside a
    narrow gap.  A map without such a place: any free column is accepted."""
    open_sky = ~occ[:, :, :k + 1].any(axis=2)   # True where the column 0..k has no obstacle
    if open_sky.all():
        return (int(np.clip(i, 0, occ.shape[0] - 1)), int(np.clip(j, 0, occ.shape[1] - 1)), int(k))
    # for every open column: the distance (in cells) to the nearest column that is not open
    width = distance_transform_edt(open_sky)
    cells = np.argwhere(width > room)           # open columns with enough room around them
    if len(cells) == 0:
        cells = np.argwhere(open_sky)           # no such place: accept any open column
    if len(cells) == 0:
        raise SystemExit("no free take-off column at this altitude: raise alt or lower safety")
    bi, bj = cells[np.argmin(((cells - [i, j]) ** 2).sum(axis=1))]
    return (int(bi), int(bj), int(k))
