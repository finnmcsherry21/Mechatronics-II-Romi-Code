"""Game-track geometry and the floor image the simulated sensors look at.

All coordinates below were read from the vector drawing in
Simulation/game-track.pdf (a 2400 x 900 mm mat). They are in millimetres
with the origin at the bottom-left corner and y pointing up, the same
system as the labels printed on the PDF. Tape is 15 mm wide.
"""

import math

import numpy as np
from matplotlib.path import Path as MplPath


MAT_WIDTH_MM = 2400.0
MAT_HEIGHT_MM = 900.0
TAPE_WIDTH_MM = 15.0
DOT_DIAMETER_MM = 25.0
THIN_LINE_MM = 1.06


# ----------------------------------------------------------------------------
# Small path builders (all in mm)
# ----------------------------------------------------------------------------
def _arc(center, radius, start_deg, end_deg, step_mm=2.0):
    sweep = math.radians(end_deg - start_deg)
    count = max(2, int(abs(sweep) * radius / step_mm) + 1)
    return [(center[0] + radius * math.cos(math.radians(start_deg) + sweep * i / (count - 1)),
             center[1] + radius * math.sin(math.radians(start_deg) + sweep * i / (count - 1)))
            for i in range(count)]


def _bezier(p0, p1, p2, p3, count=80):
    points = []
    for i in range(count):
        t = i / (count - 1)
        m = 1.0 - t
        points.append((m ** 3 * p0[0] + 3 * m * m * t * p1[0] + 3 * m * t * t * p2[0] + t ** 3 * p3[0],
                       m ** 3 * p0[1] + 3 * m * m * t * p1[1] + 3 * m * t * t * p2[1] + t ** 3 * p3[1]))
    return points


def _join(*pieces):
    points = []
    for piece in pieces:
        if points and math.dist(points[-1], piece[0]) < 1e-6:
            piece = piece[1:]
        points.extend(piece)
    return points


# ----------------------------------------------------------------------------
# Black tape (15 mm wide). Names are only for plots and error messages.
# ----------------------------------------------------------------------------
TAPE_PATHS_MM = {
    "top lane (CP0)": [(150, 800), (1200, 800)],
    "lower lane, S-curve to CP2": _join(
        [(500, 600), (1400, 600)],
        _bezier((1400, 600), (1600, 600), (1600, 800), (1800, 800)),
        [(1800, 800), (2075, 800)]),
    "CP2 arc into garage": _arc((2075, 600), 200, 90, 0),
    "garage vertical (to CP3)": [(1775, 475), (1775, 100)],
    "garage cross line": [(1650, 225), (1900, 225)],
    "bottom line CP3 to CP4A": [(1775, 100), (1300, 100)],
    "circle (CP4)": _arc((1300, 300), 200, -90, 270),
    "CP5 stub": [(1150, 100), (1000, 100)],
    "wave": _join(
        _bezier((1000, 100), (920, 100), (880, 225), (800, 225)),
        _bezier((800, 225), (720, 225), (680, 100), (600, 100)),
        _bezier((600, 100), (520, 100), (480, 225), (400, 225)),
        _bezier((400, 225), (320, 225), (280, 100), (200, 100))),
    "left return to CP7": _join(
        _arc((200, 250), 150, 270, 180),
        [(50, 250), (50, 300)],
        _arc((250, 300), 200, 180, 90),
        [(250, 500), (400, 500)]),
    "spur to start": _arc((300, 700), 200, 270, 180),
}

# 25 mm black dots. Checkpoints first, then the marker dots.
CHECKPOINTS_MM = {
    "CP0": (100, 800), "CP1": (1300, 600), "CP2": (2075, 800), "CP3": (1775, 100),
    "CP4A": (1300, 100), "CP4B": (1100, 300), "CP4C": (1300, 500), "CP4D": (1500, 300),
    "CP5": (1100, 100), "CP6": (200, 100), "CP7": (400, 500),
}
MARKER_DOTS_MM = [(600, 225), (400, 100), (800, 100), (2025, 225), (2275, 225)]

# Thin black printed lines (about 1 mm).
_GARAGE_GRID = ([[(x, 350), (x, 600)] for x in range(1650, 2401, 50)] +
                [[(1650, y), (2400, y)] for y in range(350, 601, 50)])
THIN_PATHS_MM = _GARAGE_GRID + [_arc((100, 800), 81.5, 0, 360)]

# Filled black shapes.
FILLED_POLYGONS_MM = [
    [(2225, 900), (2400, 900), (2400, 725)],   # top-right corner
    [(2225, 0), (2400, 0), (2400, 175)],       # bottom-right corner
    [(65, 725.5), (135, 725.5), (135, 732.5), (65, 732.5)],   # start-box wheel marks
    [(65, 867.5), (135, 867.5), (135, 874.5), (65, 874.5)],
    [(2153.4, 212.5), (2175, 225), (2153.4, 237.5)],          # arrow head
]
ARROW_SHAFT_MM = [(2125, 225), (2157, 225)]   # 5 mm wide

# Dashed / dotted circles (5 mm stroke): (centre, radius, on_mm, off_mm).
# on_mm == 0 means a row of round dots.
DASHED_CIRCLES_MM = [
    ((2025, 225), 75, 14.73, 14.73),
    ((2275, 225), 75, 0.0, 10.03),
    ((600, 225), 25, 0.0, 9.82),
    ((800, 100), 25, 0.0, 9.82),
    ((400, 100), 25, 0.0, 9.82),
]

# Physical things the robot can hit (and the ultrasonic sensor can see).
WALL_MM = (1637.5, 362.5, 1662.5, 587.5)    # x0, y0, x1, y1
POST_CENTERS_MM = [(x, y) for x in (1650, 1900, 2150, 2400) for y in (350, 600)]
POST_SIZE_MM = 25.0
PEG_CENTERS_MM = [(600, 225), (400, 100), (800, 100)]


def _mm(points):
    return np.asarray(points, dtype=float) / 1000.0


class Track:
    """Floor image, tape centre lines, and obstacles, all in metres."""

    def __init__(self, track_config=None):
        cfg = {"raster_mm": 1.0, "posts_are_physical": True,
               "pegs_are_physical": True, "peg_radius": 0.025}
        if track_config:
            cfg.update(track_config)
        self.config = cfg
        self.width = MAT_WIDTH_MM / 1000.0
        self.height = MAT_HEIGHT_MM / 1000.0
        self.tape_paths = {name: _mm(points) for name, points in TAPE_PATHS_MM.items()}
        self.checkpoints = {name: tuple(_mm(p)) for name, p in CHECKPOINTS_MM.items()}

        segments = [np.stack([path[:-1], path[1:]], axis=1) for path in self.tape_paths.values()]
        self._tape_segments = np.concatenate(segments)       # (N, 2, 2)
        self._tape_segment_names = np.concatenate(
            [[name] * (len(path) - 1) for name, path in self.tape_paths.items()])

        self._build_obstacles()
        self._build_raster()

    # ------------------------------------------------------------------ obstacles
    def _build_obstacles(self):
        self.rectangles = [("wall", tuple(v / 1000.0 for v in WALL_MM))]
        if self.config["posts_are_physical"]:
            half = POST_SIZE_MM / 2000.0
            for cx, cy in POST_CENTERS_MM:
                cx, cy = cx / 1000.0, cy / 1000.0
                self.rectangles.append(("garage post", (cx - half, cy - half, cx + half, cy + half)))
        self.circles = []
        if self.config["pegs_are_physical"]:
            for cx, cy in PEG_CENTERS_MM:
                self.circles.append(("peg", (cx / 1000.0, cy / 1000.0), self.config["peg_radius"]))

        edges = []
        for _, (x0, y0, x1, y1) in self.rectangles:
            edges += [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)),
                      ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
        self._edges = np.asarray(edges, dtype=float).reshape(-1, 2, 2)

    def collision(self, x, y, radius):
        """Name of the obstacle a robot of *radius* at (x, y) touches, or None."""
        for name, (x0, y0, x1, y1) in self.rectangles:
            dx = max(x0 - x, 0.0, x - x1)
            dy = max(y0 - y, 0.0, y - y1)
            if dx * dx + dy * dy < radius * radius:
                return name
        for name, (cx, cy), r in self.circles:
            if (x - cx) ** 2 + (y - cy) ** 2 < (radius + r) ** 2:
                return name
        return None

    def on_mat(self, x, y):
        return 0.0 <= x <= self.width and 0.0 <= y <= self.height

    def raycast(self, origin, angles, max_range, max_incidence_rad, extra_circles=()):
        """Shortest echo distance over a fan of rays, or None if nothing echoes.

        extra_circles: moving round objects such as the cup, as ((x, y), r).
        """
        ox, oy = origin
        best = None
        for angle in angles:
            dx, dy = math.cos(angle), math.sin(angle)
            hit = self._ray_hit(ox, oy, dx, dy, max_range, max_incidence_rad, extra_circles)
            if hit is not None and (best is None or hit < best):
                best = hit
        return best

    def _ray_hit(self, ox, oy, dx, dy, max_range, max_incidence, extra_circles=()):
        best = None
        if len(self._edges):
            a = self._edges[:, 0, :]
            b = self._edges[:, 1, :]
            e = b - a
            denom = dx * e[:, 1] - dy * e[:, 0]
            with np.errstate(divide="ignore", invalid="ignore"):
                wx, wy = a[:, 0] - ox, a[:, 1] - oy
                t = (wx * e[:, 1] - wy * e[:, 0]) / denom
                u = (wx * dy - wy * dx) / denom
            valid = (np.abs(denom) > 1e-12) & (t > 0) & (t <= max_range) & (u >= 0) & (u <= 1)
            if np.any(valid):
                lengths = np.hypot(e[:, 0], e[:, 1])
                cos_inc = np.abs(dx * e[:, 1] - dy * e[:, 0]) / lengths   # |ray . normal|
                valid &= cos_inc >= math.cos(max_incidence)
                if np.any(valid):
                    best = float(np.min(t[valid]))
        circles = [(c, r) for _, c, r in self.circles] + list(extra_circles)
        for (cx, cy), r in circles:
            fx, fy = ox - cx, oy - cy
            b = fx * dx + fy * dy
            c = fx * fx + fy * fy - r * r
            disc = b * b - c
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if 0 < t <= max_range and (best is None or t < best):
                    best = t
        return best

    # ------------------------------------------------------------------ floor image
    def _build_raster(self):
        res_mm = float(self.config["raster_mm"])
        self.resolution = res_mm / 1000.0
        cols = int(round(MAT_WIDTH_MM / res_mm))
        rows = int(round(MAT_HEIGHT_MM / res_mm))
        img = np.zeros((rows, cols), dtype=np.float32)
        self._res_mm = res_mm

        for points in TAPE_PATHS_MM.values():
            self._stamp_polyline(img, points, TAPE_WIDTH_MM / 2)
        for p in list(CHECKPOINTS_MM.values()) + MARKER_DOTS_MM:
            self._stamp_polyline(img, [p, p], DOT_DIAMETER_MM / 2)
        for points in THIN_PATHS_MM:
            self._stamp_polyline(img, points, THIN_LINE_MM / 2)
        self._stamp_polyline(img, ARROW_SHAFT_MM, 2.5)
        for center, radius, on_mm, off_mm in DASHED_CIRCLES_MM:
            circumference = 2 * math.pi * radius
            if on_mm <= 0:
                count = int(circumference / off_mm)
                for i in range(count):
                    a = 2 * math.pi * i / count
                    p = (center[0] + radius * math.cos(a), center[1] + radius * math.sin(a))
                    self._stamp_polyline(img, [p, p], 2.5)
            else:
                period = on_mm + off_mm
                start = 0.0
                while start < circumference:
                    a0 = math.degrees(start / radius)
                    a1 = math.degrees(min(start + on_mm, circumference) / radius)
                    self._stamp_polyline(img, _arc(center, radius, a0, a1, 1.0), 2.5)
                    start += period
        polygons = FILLED_POLYGONS_MM + [self._rect_poly(WALL_MM)]
        half = POST_SIZE_MM / 2
        polygons += [self._rect_poly((cx - half, cy - half, cx + half, cy + half))
                     for cx, cy in POST_CENTERS_MM]
        for poly in polygons:
            self._fill_polygon(img, poly)

        self.floor = img                       # exact print, 0 = white, 1 = black
        sigma_px = 0.0015 / self.resolution
        self.sensed = _gaussian_blur(img, sigma_px)

    def set_sensor_blur(self, sigma_m):
        self.sensed = _gaussian_blur(self.floor, sigma_m / self.resolution)

    @staticmethod
    def _rect_poly(rect):
        x0, y0, x1, y1 = rect
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    def _stamp_polyline(self, img, points, half_width_mm):
        res = self._res_mm
        pts = np.asarray(points, dtype=float) / res
        hw = half_width_mm / res
        rows, cols = img.shape
        for a, b in zip(pts[:-1], pts[1:]):
            x0 = max(int(math.floor(min(a[0], b[0]) - hw - 1)), 0)
            x1 = min(int(math.ceil(max(a[0], b[0]) + hw + 1)), cols - 1)
            y0 = max(int(math.floor(min(a[1], b[1]) - hw - 1)), 0)
            y1 = min(int(math.ceil(max(a[1], b[1]) + hw + 1)), rows - 1)
            if x1 < x0 or y1 < y0:
                continue
            xs = np.arange(x0, x1 + 1) + 0.5
            ys = np.arange(y0, y1 + 1) + 0.5
            gx, gy = np.meshgrid(xs, ys)
            ab = b - a
            length_sq = float(ab @ ab)
            if length_sq > 0:
                t = np.clip(((gx - a[0]) * ab[0] + (gy - a[1]) * ab[1]) / length_sq, 0, 1)
            else:
                t = 0.0
            d = np.hypot(gx - (a[0] + t * ab[0]), gy - (a[1] + t * ab[1]))
            coverage = np.clip(hw - d + 0.5, 0.0, 1.0).astype(np.float32)
            view = img[y0:y1 + 1, x0:x1 + 1]
            np.maximum(view, coverage, out=view)

    def _fill_polygon(self, img, polygon):
        res = self._res_mm
        poly = np.asarray(polygon, dtype=float) / res
        rows, cols = img.shape
        x0 = max(int(math.floor(poly[:, 0].min())), 0)
        x1 = min(int(math.ceil(poly[:, 0].max())), cols - 1)
        y0 = max(int(math.floor(poly[:, 1].min())), 0)
        y1 = min(int(math.ceil(poly[:, 1].max())), rows - 1)
        if x1 < x0 or y1 < y0:
            return
        gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
        inside = MplPath(poly).contains_points(np.column_stack([gx.ravel(), gy.ravel()]))
        view = img[y0:y1 + 1, x0:x1 + 1]
        view[inside.reshape(view.shape)] = 1.0

    def darkness_at(self, points):
        """Blurred floor darkness (0 white .. 1 black) at an (N, 2) array of points in m."""
        pts = np.asarray(points, dtype=float) / self.resolution - 0.5
        rows, cols = self.sensed.shape
        x = np.clip(pts[:, 0], 0, cols - 1.001)
        y = np.clip(pts[:, 1], 0, rows - 1.001)
        x0 = x.astype(int)
        y0 = y.astype(int)
        fx = x - x0
        fy = y - y0
        s = self.sensed
        value = (s[y0, x0] * (1 - fx) * (1 - fy) + s[y0, x0 + 1] * fx * (1 - fy) +
                 s[y0 + 1, x0] * (1 - fx) * fy + s[y0 + 1, x0 + 1] * fx * fy)
        off = (np.asarray(points)[:, 0] < 0) | (np.asarray(points)[:, 0] > self.width) | \
              (np.asarray(points)[:, 1] < 0) | (np.asarray(points)[:, 1] > self.height)
        value[off] = 0.0   # table beyond the mat assumed light
        return value

    def nearest_tape(self, point):
        """(distance m, tape name) from *point* to the nearest tape centre line."""
        p = np.asarray(point, dtype=float)
        a = self._tape_segments[:, 0, :]
        ab = self._tape_segments[:, 1, :] - a
        length_sq = np.einsum("ij,ij->i", ab, ab)
        t = np.clip(np.einsum("ij,ij->i", p - a, ab) / np.where(length_sq > 0, length_sq, 1), 0, 1)
        closest = a + ab * t[:, None]
        d = np.hypot(closest[:, 0] - p[0], closest[:, 1] - p[1])
        i = int(np.argmin(d))
        return float(d[i]), str(self._tape_segment_names[i])

    # ------------------------------------------------------------------ drawing
    def draw(self, ax, show_labels=True, alpha=1.0, step=1):
        ax.imshow(1.0 - self.floor[::step, ::step], cmap="gray", vmin=0, vmax=1, origin="lower",
                  extent=(0, self.width, 0, self.height), interpolation="bilinear",
                  alpha=alpha, zorder=0)
        from matplotlib.patches import Rectangle, Circle
        for name, (x0, y0, x1, y1) in self.rectangles:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec="tab:red",
                                   lw=1.2, zorder=3))
        for name, (cx, cy), r in self.circles:
            ax.add_patch(Circle((cx, cy), r, fill=False, ec="tab:red", lw=1.0, ls="--", zorder=3))
        if show_labels:
            for name, (x, y) in self.checkpoints.items():
                ax.annotate(name, (x, y), xytext=(4, 6), textcoords="offset points",
                            fontsize=7, color="tab:blue", zorder=4)
        ax.set_xlim(0, self.width)
        ax.set_ylim(0, self.height)
        ax.set_aspect("equal")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")


def _gaussian_blur(img, sigma_px):
    if sigma_px <= 0.05:
        return img.copy()
    radius = max(1, int(math.ceil(3 * sigma_px)))
    offsets = np.arange(-radius, radius + 1)
    kernel = np.exp(-0.5 * (offsets / sigma_px) ** 2)
    kernel /= kernel.sum()
    out = img
    for axis in (0, 1):
        padded = np.pad(out, [(radius, radius) if a == axis else (0, 0) for a in (0, 1)], mode="edge")
        acc = np.zeros_like(out)
        n = out.shape[axis]
        for k, weight in zip(range(2 * radius + 1), kernel):
            acc += weight * (padded[k:k + n, :] if axis == 0 else padded[:, k:k + n])
        out = acc
    return out.astype(np.float32)


_TRACK_CACHE = {}


def get_track(track_config=None, sensor_blur=0.0015):
    """Build (or reuse) a Track. Rasterising takes ~1 s, so sweeps share one."""
    key = (tuple(sorted((track_config or {}).items())), sensor_blur)
    if key not in _TRACK_CACHE:
        track = Track(track_config)
        if abs(sensor_blur - 0.0015) > 1e-12:
            track.set_sensor_blur(sensor_blur)
        _TRACK_CACHE[key] = track
    return _TRACK_CACHE[key]
