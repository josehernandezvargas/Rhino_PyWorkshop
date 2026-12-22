#! python3
"""Overhang, bridge and unsupported-bead check for layered toolpaths.

Python port of the support analysis in the gcode-review viewer
(github.com/josehernandezvargas/gcode-review, src/analysis/support.ts and
materials.ts), so a Grasshopper script and the G-code viewer judge a print the
same way: same material profiles, same classes, same colours.

The check looks at the beads that are actually laid down, not at a mesh. Each
bead is `bead_width` wide and sits on the layer printed before it. Points are
sampled every half bead width along every segment. At each point:

1. The nearest bead of the previous layer is looked up. When it is a full bead
   width or more away, nothing is under the bead there: the point is in the air.
2. Otherwise both bead edges (half a bead width either side, across the
   direction of travel) are checked. How far an edge sticks out past the
   material below is the overhang `o`; with the rise `dz` between the layers the
   overhang angle (degrees from vertical) is atan(o / dz).
3. Points at the height of the lowest bead sit on the plate.

Each segment is then judged once, and consecutive problem segments along one
path form a run, judged as a whole:

- still touching the bead below, but stepping out past the limit: steep overhang;
- in the air, straight, anchored at both ends: a bridge, fine up to `max_bridge`;
- in the air with a loose end, or curving: unsupported, fine up to `max_unsupported`.

Runs that sit on a run of the same kind on the layer below merge into one issue,
so a wall that keeps leaning out is reported once.

Pure Python (only iolib), no Rhino: importable and tested headless
(tests/test_supportlib.py). The Rhino side (coloured filament meshes) is
printlib.support_filaments.
"""

import math
import re

import iolib as io

# ---------------------------------------------------------------------------
# Material profiles (same ids and guideline values as gcode-review)
# ---------------------------------------------------------------------------

# max_overhang: degrees from vertical. 45 means each layer may step out by one
#     layer height.
# max_bridge: longest straight span over nothing, anchored at both ends (mm).
# max_unsupported: longest bead hanging in the air with a loose end (mm).
# bead_width / layer_height: (min, max) the material is normally printed at.
# max_layer_to_width: layer height as a share of the bead width.
# Rules of thumb, not guarantees: tune them per material, nozzle or mix.
# hang_length: longest piece of fresh filament that hangs from the nozzle before it
#     tears under its own weight (mm), used by saglib only (gcode-review has no such
#     value). PLACEHOLDERS, measure yours: extrude straight down and measure the piece
#     that falls off. Concrete and clay: a mortar of 1 kPa yield stress and
#     2140 kg/m3. Plastics: set so that max_bridge sags by one 0.2 mm layer.
# Concrete: 17.5 deg is the reference measured for cementitious corbelling
# without support (Arup, cited in Appl. Sci. 2024, 14(17), 7800); fresh
# concrete cannot bridge, so any span over a gap wider than a bead is flagged.
MATERIAL_PROFILES = {
    "pla": {
        "name": "PLA", "max_overhang": 45.0, "max_bridge": 50.0, "max_unsupported": 2.0,
        "hang_length": 1560.0,
        "bead_width": (0.2, 1.2), "layer_height": (0.05, 0.6), "max_layer_to_width": 0.8,
    },
    "abs": {
        "name": "ABS / ASA", "max_overhang": 45.0, "max_bridge": 30.0, "max_unsupported": 1.5,
        "hang_length": 560.0,
        "bead_width": (0.2, 1.2), "layer_height": (0.05, 0.6), "max_layer_to_width": 0.8,
    },
    "nylon": {
        "name": "Nylon (PA)", "max_overhang": 40.0, "max_bridge": 20.0, "max_unsupported": 1.0,
        "hang_length": 250.0,
        "bead_width": (0.2, 1.2), "layer_height": (0.05, 0.5), "max_layer_to_width": 0.75,
    },
    "clay": {
        "name": "Clay / ceramic paste", "max_overhang": 30.0, "max_bridge": 5.0, "max_unsupported": 2.0,
        "hang_length": 80.0,
        "bead_width": (1.0, 12.0), "layer_height": (0.5, 6.0), "max_layer_to_width": 0.6,
    },
    "concrete": {
        "name": "Concrete / mortar", "max_overhang": 20.0, "max_bridge": 0.0, "max_unsupported": 5.0,
        "hang_length": 80.0,
        "bead_width": (10.0, 80.0), "layer_height": (5.0, 30.0), "max_layer_to_width": 0.6,
    },
}
DEFAULT_MATERIAL = "concrete"

_PROFILE_KEYWORDS = (
    ("concrete", re.compile(r"concrete|mortar|cement|3dcp", re.I)),
    ("clay", re.compile(r"clay|ceramic|porcelain|terracotta|stoneware|earth", re.I)),
    ("nylon", re.compile(r"nylon|\bpa(6|12|-?cf|-?gf)?\b|polyamide", re.I)),
    ("abs", re.compile(r"\babs\b|\basa\b", re.I)),
    ("pla", re.compile(r"\bpla\b", re.I)),
)

# Support classes, worst last. Index into CLASS_NAMES / CLASS_COLORS.
NONE, OK, NEAR_LIMIT, BRIDGE, STEEP, LONG_BRIDGE, UNSUPPORTED = range(7)
CLASS_NAMES = ("not analysed", "supported", "near the limit", "bridge within limit",
               "steep overhang", "bridge too long", "unsupported")
# RGB, the gcode-review palette (src/render/colors.ts, SUPPORT_CLASS_COLORS).
CLASS_COLORS = (
    (138, 143, 150),  # grey: not analysed
    (63, 191, 111),   # green: supported
    (242, 194, 48),   # yellow: near the limit
    (53, 196, 224),   # cyan: bridge within limit
    (255, 122, 26),   # orange: steep overhang
    (214, 63, 208),   # magenta: bridge too long
    (255, 45, 45),    # red: unsupported
)

# Share of the overhang limit past which a point counts as near the limit.
NEAR_LIMIT_SHARE = 0.8
# A run of air whose ends are this close to a straight line is a bridge.
BRIDGE_STRAIGHTNESS = 0.9
# Total sample points before the sampling step is widened.
SAMPLE_BUDGET = 1500000
# Most samples along one segment.
MAX_SAMPLES_PER_SEGMENT = 256
MAX_ISSUES_PER_GROUP = 200

_PENDING = 255
_S_OK, _S_NEAR, _S_STEEP, _S_AIR = 0, 1, 2, 3


def match_material(text):
    """Profile id for a material name ("Concrete", "PLA", "3DCP"), else None."""
    if not text:
        return None
    text = str(text).strip()
    if text.lower() in MATERIAL_PROFILES:
        return text.lower()
    for profile_id, pattern in _PROFILE_KEYWORDS:
        if pattern.search(text):
            return profile_id
    return None


def get_material_profile(material=None, max_overhang=None, max_bridge=None, max_unsupported=None,
                         max_overhang_pct=None, hang_length=None):
    """Material profile (a copy) by id or name, with optional limit overrides.

    material: profile id ("concrete", "clay", "pla", "abs", "nylon"), a name
        that matches one ("Concrete / mortar", "3DCP"), or a dict with the
        profile keys. None gives DEFAULT_MATERIAL.
    max_overhang, max_bridge, max_unsupported: replace the guideline value
        when given (None keeps it).
    max_overhang_pct: optional second overhang limit, the edge step per layer
        as % of the bead width (e.g. 15). A bead is steep when it is past
        either limit. Profiles have none by default (None).
    hang_length: replaces the profile's hang length (mm, > 0), see saglib.

    Raises iolib.ValidationError for an unknown material or an invalid limit.
    """
    if isinstance(material, dict):
        base = dict(MATERIAL_PROFILES[DEFAULT_MATERIAL])
        base.update(material)
        profile = base
        profile.setdefault("id", "custom")
    else:
        profile_id = match_material(material) if material else DEFAULT_MATERIAL
        if profile_id is None:
            raise io.ValidationError("Unknown material {!r}. Use one of: {}.".format(
                material, ", ".join(sorted(MATERIAL_PROFILES))))
        profile = dict(MATERIAL_PROFILES[profile_id])
        profile["id"] = profile_id
    if max_overhang is not None:
        profile["max_overhang"] = io.validate_scalar("max_overhang", max_overhang, min_value=0, max_value=89.9)
    if max_overhang_pct is not None:
        profile["max_overhang_pct"] = io.validate_scalar("max_overhang_pct", max_overhang_pct, min_value=0)
    profile.setdefault("max_overhang_pct", None)
    if max_bridge is not None:
        profile["max_bridge"] = io.validate_scalar("max_bridge", max_bridge, min_value=0)
    if max_unsupported is not None:
        profile["max_unsupported"] = io.validate_scalar("max_unsupported", max_unsupported, min_value=0)
    if hang_length is not None:
        profile["hang_length"] = io.validate_scalar("hang_length", hang_length, min_value=0, allow_zero=False)
    return profile


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def xyz(point):
    """(x, y, z) floats from a tuple/list or an object with X, Y, Z (Point3d)."""
    if hasattr(point, "X"):
        return float(point.X), float(point.Y), float(point.Z)
    return float(point[0]), float(point[1]), float(point[2])


def _walk_cells(x0, y0, x1, y1, cell, visit):
    """Visit every grid cell the segment crosses (Amanatides-Woo)."""
    cx = int(math.floor(x0 / cell))
    cy = int(math.floor(y0 / cell))
    end_x = int(math.floor(x1 / cell))
    end_y = int(math.floor(y1 / cell))
    dx = x1 - x0
    dy = y1 - y0
    step_x = 1 if dx > 0 else (-1 if dx < 0 else 0)
    step_y = 1 if dy > 0 else (-1 if dy < 0 else 0)
    t_delta_x = cell / abs(dx) if step_x else math.inf
    t_delta_y = cell / abs(dy) if step_y else math.inf
    if step_x > 0:
        t_max_x = ((cx + 1) * cell - x0) / dx
    elif step_x < 0:
        t_max_x = (cx * cell - x0) / dx
    else:
        t_max_x = math.inf
    if step_y > 0:
        t_max_y = ((cy + 1) * cell - y0) / dy
    elif step_y < 0:
        t_max_y = (cy * cell - y0) / dy
    else:
        t_max_y = math.inf
    for _ in range(100000):
        visit(cx, cy)
        if cx == end_x and cy == end_y:
            return
        if t_max_x < t_max_y:
            cx += step_x
            t_max_x += t_delta_x
        else:
            cy += step_y
            t_max_y += t_delta_y
        if t_max_x > 1 and t_max_y > 1 and (cx != end_x or cy != end_y):
            visit(end_x, end_y)
            return


def is_point(value):
    """True for one point: an object with X, or a sequence of 3 numbers."""
    if hasattr(value, "X"):
        return True
    if isinstance(value, (list, tuple)) and len(value) == 3:
        return all(io.is_number(v) for v in value)
    return False


def layer_paths(layer):
    """Paths of one layer as lists of (x, y, z), None points dropped.

    layer: a list of paths (each a list of points), or a single path given as
    the layer itself (a list of points).
    """
    paths = io.as_list(layer)
    if paths and is_point(paths[0]):
        paths = [paths]
    return [[xyz(p) for p in io.as_list(path) if p is not None] for path in paths]


class BeadIndex(object):
    """Bead segments of one layer in a plan grid, to look up what lies under a point.

    reach: largest search radius (mm) the lookups will use. Segments are
    (x0, y0, z0, x1, y1, z1) and are found by the id they were added with.
    """

    def __init__(self, reach):
        self.cell = max(float(reach), 1e-3)  # a 3x3 neighbourhood covers the reach
        self._grid = {}
        self._segs = {}

    def add(self, seg_id, seg):
        self._segs[seg_id] = seg
        grid = self._grid
        _walk_cells(seg[0], seg[1], seg[3], seg[4], self.cell,
                    lambda cx, cy: grid.setdefault((cx, cy), []).append(seg_id))

    def within(self, px, py, radius):
        """(distance, z, id, t) of every segment closer than radius in plan.

        z is the height at the closest point, t its position on the segment (0..1).
        """
        limit_sq = radius * radius
        found = []
        cx = int(math.floor(px / self.cell))
        cy = int(math.floor(py / self.cell))
        seen = set()
        for gx in (cx - 1, cx, cx + 1):
            for gy in (cy - 1, cy, cy + 1):
                for i in self._grid.get((gx, gy), ()):
                    if i in seen:
                        continue
                    seen.add(i)
                    ax, ay, az, bx, by, bz = self._segs[i]
                    dx = bx - ax
                    dy = by - ay
                    len_sq = dx * dx + dy * dy
                    t = ((px - ax) * dx + (py - ay) * dy) / len_sq if len_sq > 0 else 0.0
                    t = 0.0 if t < 0 else (1.0 if t > 1 else t)
                    ex = ax + dx * t - px
                    ey = ay + dy * t - py
                    dist_sq = ex * ex + ey * ey
                    if dist_sq < limit_sq:
                        found.append((math.sqrt(dist_sq), az + (bz - az) * t, i, t))
        return found

    def nearest(self, px, py, radius):
        """The closest entry of within, or None when nothing is that close."""
        found = self.within(px, py, radius)
        return min(found, key=lambda hit: hit[0]) if found else None


def _median(values):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[len(ordered) // 2]


def _fmt_length(mm):
    return "{:.2f} m".format(mm / 1000.0) if mm >= 1000 else "{:.1f} mm".format(mm)


def _fmt_limit(value):
    return "{:g}".format(value)


def _overhang_limit_text(profile):
    """'20 deg' or '20 deg / 15% of bead width'."""
    text = "{} deg".format(_fmt_limit(profile["max_overhang"]))
    if profile.get("max_overhang_pct") is not None:
        text += " / {}% of bead width".format(_fmt_limit(profile["max_overhang_pct"]))
    return text


class SupportReport(object):
    """Result of analyze_support.

    classes: per layer, per path, one class per segment (see CLASS_NAMES).
    groups: issue groups, each {"kind", "label", "count", "issues"}, an issue
        being {"kind", "message", "point" (x, y, z), "layer"} (layer from 0).
    stats: lengths per class (mm), bridge_count, longest_bridge,
        max_overhang (deg from vertical, on beads still touching the one
        below), max_overhang_pct (the same overhang as the edge step per
        layer in % of the bead width), median_layer_height.
    warnings: bead width or layer height outside what the material is
        normally printed at.
    """

    def __init__(self, profile, bead_width, classes, groups, stats, warnings, coarsened):
        self.profile = profile
        self.bead_width = bead_width
        self.classes = classes
        self.groups = groups
        self.stats = stats
        self.warnings = warnings
        self.coarsened = coarsened

    @property
    def issue_count(self):
        return sum(g["count"] for g in self.groups)

    def count(self, kind):
        for g in self.groups:
            if g["kind"] == kind:
                return g["count"]
        return 0

    def _issues(self, kind):
        for g in self.groups:
            if g["kind"] == kind:
                return g["issues"]
        return []

    def summary(self):
        """One line for a component warning, e.g. '2 steep overhangs up to 31.0 deg ...'."""
        p = self.profile
        s = self.stats
        parts = []
        steep = self.count("steep-overhang")
        if steep:
            issues = self._issues("steep-overhang")
            parts.append("{} steep overhang{} up to {:.1f} deg / {:.0f}% of bead width (limit {})".format(
                steep, "s" if steep > 1 else "", max(i["angle"] for i in issues), max(i["pct"] for i in issues),
                _overhang_limit_text(p)))
        bridges = self.count("long-bridge")
        if bridges:
            parts.append("{} bridge{} up to {:.0f} mm (limit {} mm)".format(
                bridges, "s" if bridges > 1 else "", max(i["span"] for i in self._issues("long-bridge")),
                _fmt_limit(p["max_bridge"])))
        loose = self.count("unsupported")
        if loose:
            parts.append("{} unsupported bead{} up to {:.0f} mm in the air (limit {} mm)".format(
                loose, "s" if loose > 1 else "", max(i["span"] for i in self._issues("unsupported")),
                _fmt_limit(p["max_unsupported"])))
        if not parts:
            # (Single samples past the limit, shorter than a bead width, are
            # carried by the bead itself, so no steepest angle is quoted here.)
            return "Support OK for {}: no overhang past {}{}.".format(
                p["name"], _overhang_limit_text(p),
                ", {} bridge{} within limit".format(s["bridge_count"], "s" if s["bridge_count"] != 1 else "")
                if s["bridge_count"] else "")
        return "{}: {}.".format(p["name"], ", ".join(parts))

    def report_lines(self):
        """Readable report: summary, share of length per class, every issue, warnings."""
        s = self.stats
        total = s["extruded"] or 1.0
        lines = [self.summary(), "Bead width {:g} mm, median layer height {}.".format(
            self.bead_width, "{:.2f} mm".format(s["median_layer_height"]) if s["median_layer_height"] else "n/a")]
        for cls, key in ((OK, "ok"), (NEAR_LIMIT, "near_limit"), (BRIDGE, "bridge"), (STEEP, "steep"),
                         (LONG_BRIDGE, "long_bridge"), (UNSUPPORTED, "unsupported")):
            if s[key] > 0:
                lines.append("  {}: {} ({:.0f}%)".format(CLASS_NAMES[cls], _fmt_length(s[key]), 100.0 * s[key] / total))
        for g in self.groups:
            lines.append("{} ({}):".format(g["label"], g["count"]))
            for issue in g["issues"]:
                lines.append("  " + issue["message"])
        lines.extend("Warning: " + w for w in self.warnings)
        if self.coarsened:
            lines.append("Sampling was widened to keep the check fast on this many paths.")
        return lines


# ---------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------

def analyze_support(layers, bead_width, profile=None, max_issues=MAX_ISSUES_PER_GROUP):
    """Overhangs, bridges and unsupported beads of a layered toolpath.

    layers: list of layers in print order, each a list of paths, each path a
        list of points (x, y, z) or objects with X, Y, Z. A path is printed
        continuously; a jump to a point that is not where the bead ended is a
        travel (paths joined end to start count as one bead). A single path per
        layer can also be given as the layer itself (a list of points).
    bead_width: printed bead width (mm), > 0.
    profile: dict from get_material_profile, or a material id/name. Default
        concrete.

    Returns a SupportReport.
    """
    if not isinstance(profile, dict) or "max_overhang" not in profile:
        profile = get_material_profile(profile)
    elif "max_overhang_pct" not in profile:
        profile = dict(profile, max_overhang_pct=None)
    w = io.validate_scalar("bead_width", bead_width, min_value=0, allow_zero=False)
    half = w / 2.0

    # ---- Flatten to segments: (x0, y0, z0, x1, y1, z1), with path breaks.
    segs = []          # segment coordinates
    seg_layer = []     # layer index of each segment
    layer_ranges = []  # (first, end) segment index per layer
    classes = []       # nested output, filled at the end
    index_map = []     # (layer, path) -> list of segment ids
    for li, layer in enumerate(io.as_list(layers)):
        first = len(segs)
        layer_map = []
        for pts in layer_paths(layer):
            ids = []
            for k in range(len(pts) - 1):
                ids.append(len(segs))
                segs.append(pts[k] + pts[k + 1])
                seg_layer.append(li)
            layer_map.append(ids)
        layer_ranges.append((first, len(segs)))
        index_map.append(layer_map)

    n = len(segs)
    seg_class = [NONE] * n
    seg_len = [math.hypot(s[3] - s[0], s[4] - s[1]) for s in segs]
    tan_limit = math.tan(math.radians(min(profile["max_overhang"], 89.9)))
    pct_limit = profile.get("max_overhang_pct")
    step_limit = w * pct_limit / 100.0 if pct_limit is not None else math.inf

    # ---- Pass 1: printed layers, typical layer rise, total length.
    total_length = sum(seg_len)
    min_z = min([min(s[2], s[5]) for s, length in zip(segs, seg_len) if length > 1e-6] or [0.0])
    layer_z = []
    for first, end in layer_ranges:
        zs = [segs[i][2] for i in range(first, end) if seg_len[i] > 1e-6]
        layer_z.append(_median(zs) if zs else None)
    printed = [z for z in layer_z if z is not None]
    rises = [b - a for a, b in zip(printed, printed[1:]) if b - a > 1e-4]
    median_rise = _median(rises)
    bed_tolerance = 0.5 * (median_rise if median_rise is not None else w * 0.5)
    min_rise = 0.25 * (median_rise if median_rise is not None else w * 0.5)

    spacing = w / 2.0
    coarsened = False
    if total_length / spacing > SAMPLE_BUDGET:
        spacing = total_length / SAMPLE_BUDGET
        coarsened = True

    stats = {
        "extruded": total_length, "ok": 0.0, "near_limit": 0.0, "steep": 0.0, "bridge": 0.0,
        "long_bridge": 0.0, "unsupported": 0.0, "bridge_count": 0, "longest_bridge": 0.0,
        "max_overhang": 0.0, "max_overhang_pct": 0.0, "median_layer_height": median_rise,
    }

    # ---- Beads of the previous printed layer.
    search_radius = 1.5 * w
    bead_index = BeadIndex(search_radius)

    def index_layer(first, end):
        index = BeadIndex(search_radius)
        for i in range(first, end):
            if seg_len[i] > 1e-6:
                index.add(i, segs[i])
        return index

    def edge_overhang(ex, ey):
        hit = bead_index.nearest(ex, ey, search_radius)
        return w if hit is None else max(0.0, hit[0] - half)

    # ---- Issue regions, merged across layers (union-find).
    regions = []
    seg_region = [-1] * n

    def find(rid):
        while regions[rid]["parent"] != rid:
            regions[rid]["parent"] = regions[regions[rid]["parent"]]["parent"]
            rid = regions[rid]["parent"]
        return rid

    def merge(a, b):
        ra, rb = find(a), find(b)
        if ra == rb:
            return
        keep, drop = (ra, rb) if ra < rb else (rb, ra)
        k, d = regions[keep], regions[drop]
        d["parent"] = keep
        k["first_layer"] = min(k["first_layer"], d["first_layer"])
        k["last_layer"] = max(k["last_layer"], d["last_layer"])
        k["length"] += d["length"]
        k["max_span"] = max(k["max_span"], d["max_span"])
        k["max_angle"] = max(k["max_angle"], d["max_angle"])
        k["max_pct"] = max(k["max_pct"], d["max_pct"])
        if d["worst"] > k["worst"]:
            for key in ("worst", "point", "layer", "why"):
                k[key] = d[key]

    def assign(run, cls):
        for i in range(run["first"], run["last"] + 1):
            if seg_class[i] == _PENDING:
                seg_class[i] = cls

    def report(run, kind, worst, why):
        rid = len(regions)
        regions.append({
            "kind": kind, "parent": rid, "first_layer": run["layer"], "last_layer": run["layer"],
            "length": run["length"], "max_span": run["span"], "max_angle": run["max_angle"],
            "max_pct": run["max_pct"],
            "worst": worst, "point": run["wpt"], "layer": run["layer"], "why": why,
        })
        for i in range(run["first"], run["last"] + 1):
            if seg_class[i] == _PENDING:
                seg_region[i] = rid
        for other in run["below"]:
            if regions[find(other)]["kind"] == kind:
                merge(rid, other)

    state = {"run": None, "prev_good": False}

    def close_run(end_anchored):
        run = state["run"]
        state["run"] = None
        if run is None:
            return
        end_anchored = end_anchored or run["last_good"]
        if not run["has_air"]:
            # Overhangs shorter than a bead width are carried by the bead itself.
            if run["span"] < w:
                assign(run, NEAR_LIMIT)
                return
            report(run, "steep-overhang", run["max_angle"], "")
            assign(run, STEEP)
            return
        chord = math.hypot(run["ex"] - run["sx"], run["ey"] - run["sy"])
        straight = run["length"] <= 2 * w or chord >= BRIDGE_STRAIGHTNESS * run["length"]
        if run["start_anchored"] and end_anchored and straight:
            stats["longest_bridge"] = max(stats["longest_bridge"], run["span"])
            if run["span"] <= profile["max_bridge"]:
                assign(run, BRIDGE)
                stats["bridge_count"] += 1
                return
            report(run, "long-bridge", run["span"], "")
            assign(run, LONG_BRIDGE)
            return
        if run["span"] <= profile["max_unsupported"]:
            assign(run, NEAR_LIMIT)
            return
        if not run["start_anchored"] and not end_anchored:
            why = "no anchor"
        elif not straight:
            why = "curved, not a bridge"
        else:
            why = "one loose end"
        report(run, "unsupported", run["span"], why)
        assign(run, UNSUPPORTED)

    # ---- Pass 2: layer by layer, sampled against the layer below.
    have_below = False
    for li, (first, end) in enumerate(layer_ranges):
        state["prev_good"] = False
        printed_here = False
        last_end = None
        for i in range(first, end):
            x0, y0, z0, x1, y1, z1 = segs[i]
            length = seg_len[i]
            if length < 1e-6:
                seg_class[i] = OK
                continue
            printed_here = True
            # A path ends where the next segment does not start at its end (a
            # travel); paths that join end to start are one continuous bead.
            if last_end is None or math.hypot(x0 - last_end[0], y0 - last_end[1], z0 - last_end[2]) > w * 0.25:
                close_run(False)
                state["prev_good"] = False
            last_end = (x1, y1, z1)

            bad_len = air_len = near_len = 0.0
            seg_max_angle = 0.0
            seg_max_pct = 0.0
            worst_d = -1.0
            wpt = (x0, y0, z0)
            first_good = last_good = False
            below = []
            nx = -(y1 - y0) / length
            ny = (x1 - x0) / length
            samples = min(MAX_SAMPLES_PER_SEGMENT, max(1, int(math.ceil(length / spacing))))
            step = length / samples
            for k in range(samples):
                t = (k + 0.5) / samples
                px = x0 + (x1 - x0) * t
                py = y0 + (y1 - y0) * t
                pz = z0 + (z1 - z0) * t
                sample = _S_OK
                angle = 0.0
                out = 0.0
                if pz - min_z <= bed_tolerance:
                    sample = _S_OK
                elif not have_below:
                    sample = _S_AIR
                    out = w
                else:
                    hit = bead_index.nearest(px, py, w)
                    if hit is None:
                        sample = _S_AIR
                        out = w
                        # Look a little wider to tie this run to a problem right below it.
                        hit = bead_index.nearest(px, py, search_radius)
                        if hit is not None and seg_region[hit[2]] >= 0:
                            below.append(seg_region[hit[2]])
                    else:
                        if seg_region[hit[2]] >= 0:
                            below.append(seg_region[hit[2]])
                        rise = pz - hit[1]
                        if rise >= min_rise:
                            # (A smaller rise leans on the bead sideways: no overhang angle.)
                            out = max(edge_overhang(px + nx * half, py + ny * half),
                                      edge_overhang(px - nx * half, py - ny * half))
                            ratio = out / rise
                            angle = math.degrees(math.atan(ratio))
                            if ratio > tan_limit + 1e-9 or out > step_limit + 1e-9:
                                sample = _S_STEEP
                            elif (angle > NEAR_LIMIT_SHARE * profile["max_overhang"]
                                  or out > NEAR_LIMIT_SHARE * step_limit):
                                sample = _S_NEAR
                if sample != _S_AIR:
                    if angle > stats["max_overhang"]:
                        stats["max_overhang"] = angle
                    if out > stats["max_overhang_pct"] * w / 100.0:
                        stats["max_overhang_pct"] = 100.0 * out / w
                good = sample <= _S_NEAR
                if k == 0:
                    first_good = good
                if k == samples - 1:
                    last_good = good
                if sample == _S_NEAR:
                    near_len += step
                elif sample >= _S_STEEP:
                    bad_len += step
                    if sample == _S_AIR:
                        air_len += step
                    else:
                        seg_max_angle = max(seg_max_angle, angle)
                        seg_max_pct = max(seg_max_pct, 100.0 * out / w)
                    if out > worst_d:
                        worst_d = out
                        wpt = (px, py, pz)

            # Judge the segment once: a problem needs a bead width (or half the segment) of it.
            if bad_len < min(0.5 * length, w):
                close_run(True)
                seg_class[i] = NEAR_LIMIT if near_len + bad_len >= 0.5 * length else OK
                state["prev_good"] = True
                continue

            seg_class[i] = _PENDING
            run = state["run"]
            if run is None:
                run = {
                    "start_anchored": state["prev_good"] or first_good, "has_air": False,
                    "length": 0.0, "span": 0.0, "sx": x0, "sy": y0, "ex": x1, "ey": y1,
                    "first": i, "last": i, "layer": li, "max_angle": 0.0, "max_pct": 0.0, "worst_d": -1.0,
                    "wpt": wpt, "below": set(), "last_good": False,
                }
                state["run"] = run
            # Air only counts once there is a bead width of it.
            run["has_air"] = run["has_air"] or (air_len >= min(0.5 * length, w) and air_len >= bad_len - air_len)
            run["length"] += length
            run["span"] += bad_len
            run["ex"], run["ey"] = x1, y1
            run["last"] = i
            run["last_good"] = last_good
            run["max_angle"] = max(run["max_angle"], seg_max_angle)
            run["max_pct"] = max(run["max_pct"], seg_max_pct)
            run["below"].update(below)
            if worst_d > run["worst_d"]:
                run["worst_d"] = worst_d
                run["wpt"] = wpt
            state["prev_good"] = False
        close_run(False)
        if printed_here:
            have_below = True
            bead_index = index_layer(first, end)

    # ---- Lengths per class.
    keys = {OK: "ok", NEAR_LIMIT: "near_limit", BRIDGE: "bridge", STEEP: "steep",
            LONG_BRIDGE: "long_bridge", UNSUPPORTED: "unsupported"}
    for cls, length in zip(seg_class, seg_len):
        if cls in keys:
            stats[keys[cls]] += length

    # ---- One issue per merged region.
    groups = {
        "unsupported": {"kind": "unsupported", "label": "Unsupported bead (hanging in the air)", "count": 0, "issues": []},
        "long-bridge": {"kind": "long-bridge", "label": "Bridge longer than {} mm".format(_fmt_limit(profile["max_bridge"]))
                        if profile["max_bridge"] > 0 else "Bridge (this material cannot bridge)", "count": 0, "issues": []},
        "steep-overhang": {"kind": "steep-overhang", "label": "Overhang steeper than {}".format(
            _overhang_limit_text(profile)), "count": 0, "issues": []},
    }
    for rid, g in enumerate(regions):
        if g["parent"] != rid:
            continue
        many = g["first_layer"] != g["last_layer"]
        where = "Layers {}-{}".format(g["first_layer"] + 1, g["last_layer"] + 1) if many else "Layer {}".format(g["first_layer"] + 1)
        if g["kind"] == "steep-overhang":
            message = "{}: {}{:.1f} deg overhang, {:.0f}% of the bead width per layer, over {} (limit {})".format(
                where, "up to " if many else "", g["max_angle"], g["max_pct"], _fmt_length(g["length"]),
                _overhang_limit_text(profile))
        elif g["kind"] == "long-bridge":
            message = "{}: {}{:.1f} mm{} (limit {} mm)".format(
                where, "bridges up to " if many else "", g["max_span"], "" if many else " bridge", _fmt_limit(profile["max_bridge"]))
        else:
            message = "{}: {}{:.1f} mm in the air ({})".format(where, "up to " if many else "", g["max_span"], g["why"])
        group = groups[g["kind"]]
        group["count"] += 1
        if len(group["issues"]) < max_issues:
            group["issues"].append({"kind": g["kind"], "message": message, "point": g["point"], "layer": g["layer"],
                                    "angle": g["max_angle"], "pct": g["max_pct"], "span": g["max_span"]})
    group_list = [groups[k] for k in ("unsupported", "long-bridge", "steep-overhang") if groups[k]["count"]]

    warnings = []
    bw_min, bw_max = profile["bead_width"]
    if w < bw_min or w > bw_max:
        warnings.append("Bead width {:g} mm is outside the usual {:g}-{:g} mm for {}. Check the material or bead_width."
                        .format(w, bw_min, bw_max, profile["name"]))
    if median_rise is not None:
        lh_min, lh_max = profile["layer_height"]
        if median_rise < lh_min or median_rise > lh_max:
            warnings.append("Layer height {:.2f} mm is outside the usual {:g}-{:g} mm for {}."
                            .format(median_rise, lh_min, lh_max, profile["name"]))
        if median_rise / w > profile["max_layer_to_width"]:
            warnings.append("Layers are {:.0f}% of the bead width (limit {:.0f}%): beads may not bond or may slump."
                            .format(100.0 * median_rise / w, 100.0 * profile["max_layer_to_width"]))

    nested = [[[seg_class[i] for i in ids] for ids in layer_map] for layer_map in index_map]
    return SupportReport(profile, w, nested, group_list, stats, warnings, coarsened)
