#! python3

"""Grasshopper script: slice a wall and extract its front and back lines.

Every layer's front line is the portion of the contour between two guide lines
(start_pt_front, end_pt_front), and the back line works the same way. The start
and end are the closest points of the contour to each guide, so the lines don't
depend on the number of segments or on the seam of the contour.

Inputs:
    brep: wall to slice.
    layer_height: slicing distance.
    start_pt_front: guide line marking the start of the front line.
    end_pt_front: guide line marking the end of the front line.
    start_pt_back: guide line marking the start of the back line.
    end_pt_back: guide line marking the end of the back line.
Optional inputs:
    plane: slicing plane, or a vector for the slicing direction. Default world XY.
        The guides must cross the slice planes; short guides are extended.
    start_offset: height of the first slice above the lowest point. Default 0.
    layers: maximum number of slices, for quick tests. Default: the full height.
    max_snap: a warning is given when a guide is further than this from the
        contour. Default: 2 layer heights.
    equal_length: shorten the longer line equally at both ends so front and back
        have the same length. Default True.
Outputs:
    toolpath: complete contours, one branch per layer.
    front_lines: front line of each layer, one branch per layer.
    back_lines: back line of each layer, one branch per layer.
    guide_pts: contour points closest to the guides, one branch per layer
        (front start, front end, back start, back end).
    report: lengths, trim and snap distance per layer.

A layer without a valid front and back line keeps its contours in toolpath and
an empty branch in front_lines and back_lines, so branch numbers always match.
"""

__author__ = "jose hernandez vargas"
__version__ = "2026-12-30"

import math

import Rhino
import Rhino.Geometry as rg
import rhinoscriptsyntax as rs
from ghpythonlib import treehelpers as th

import iolib as io

ghenv.Component.Name = "Slice wall lines"
COMPONENT = ghenv.Component

GUIDES = ("start_pt_front", "end_pt_front", "start_pt_back", "end_pt_back")
MIN_CROSSING = 0.05  # sine of the smallest angle between a guide and the slices


# PROMOTE TO LIBS (to evaluate): same helper as filament_points._opt. [iolib]
def _opt(var, default):
    """Value of an optional GH input, default when missing or not connected."""
    value = globals().get(var)
    return default if value is None or value == "" else value


def read_plane(value):
    """Slicing plane from a plane or a direction vector."""
    if isinstance(value, rg.Vector3d):
        value = rg.Plane(rg.Point3d.Origin, value)
    result = rs.coerceplane(value)
    if result is None or not result.IsValid:
        raise io.ValidationError("plane must be a plane or a direction vector.")
    return result


def read_guide(name, normal):
    """Guide line from a line or curve (its two ends), checked against the slices."""
    value = _opt(name, None)
    if value is None:
        raise io.ValidationError("{} is missing.".format(name))
    if not isinstance(value, rg.Line):
        curve = rs.coercecurve(value)
        if curve is None:
            raise io.ValidationError("{} must be a line.".format(name))
        value = rg.Line(curve.PointAtStart, curve.PointAtEnd)
    if not value.IsValid:
        raise io.ValidationError("{} has no length.".format(name))
    if abs(value.UnitTangent * normal) < MIN_CROSSING:
        raise io.ValidationError("{} is parallel to the slices.".format(name))
    return value


# PROMOTE TO LIBS (to evaluate): slicing on given planes. [printlib]
def slice_layer(brep, base, height, bounds, tol):
    """Joined contours of brep at `height` along the normal of the base plane.

    A slice level with the bottom or top face is cut `tol` inside the brep and
    moved back, because a cut that coincides with a face is unreliable.
    """
    inside = min(max(height, bounds[0] + tol), bounds[1] - tol)
    cut = rg.Plane(base.PointAt(0, 0, inside), base.XAxis, base.YAxis)
    curves = rg.Brep.CreateContourCurves(brep, cut)
    curves = list(rg.Curve.JoinCurves(curves, tol)) if curves else []
    if inside != height:
        for curve in curves:
            curve.Translate(base.ZAxis * (height - inside))
    return curves


def closest(curve, pt):
    """(parameter, point, distance) of the closest point on curve."""
    _ok, t = curve.ClosestPoint(pt)
    on_curve = curve.PointAt(t)
    return t, on_curve, on_curve.DistanceTo(pt)


def deviation(piece):
    """Largest distance from a curve to the straight line between its ends."""
    chord = rg.Line(piece.PointAtStart, piece.PointAtEnd)
    ok, pline = piece.TryGetPolyline()
    pts = list(pline) if ok else [piece.PointAt(t) for t in piece.DivideByCount(50, True)]
    return max(chord.DistanceTo(pt, True) for pt in pts)


# PROMOTE TO LIBS (to evaluate): also needed to insert the toolpath. [curvelib]
def curve_portion(curve, t0, t1, tol):
    """Portion of curve from t0 to t1, and its interval along the curve.

    A closed curve has two such portions: the one closest to a straight line is
    used. The interval (a, b) follows the curve's own direction, and a > b means
    it runs across the seam. Returns (None, None) when there is no portion.
    """
    if not curve.IsClosed:
        options = [(min(t0, t1), max(t0, t1), t0 > t1)]
    else:
        options = [(t0, t1, False), (t1, t0, True)]
    first, last = curve.Domain.T0, curve.Domain.T1
    eps = (last - first) * 1e-9
    found = []
    for a, b, backwards in options:
        if curve.IsClosed:  # the seam is both ends of the domain
            a = first if a > last - eps else a
            b = last if b < first + eps else b
        piece = curve.Trim(a, b)
        if piece is None or piece.GetLength() <= tol:
            continue
        if backwards:
            piece.Reverse()
        found.append((round(deviation(piece) / tol), piece.GetLength(), piece, (a, b)))
    if not found:
        return None, None
    best = min(found, key=lambda item: item[:2])
    return best[2], best[3]


def free_intervals(domain, used):
    """Intervals of a closed curve outside the used ones, None if those overlap."""
    period = domain.T1 - domain.T0
    origin = used[0][0]
    spans = []
    for a, b in used:
        start = (a - origin) % period
        spans.append((start, start + ((b - a) % period or period)))
    spans.sort()
    ends = [s[0] for s in spans[1:]] + [period]
    gaps = []
    for (_start, end), following in zip(spans, ends):
        if end > following + period * 1e-9:
            return None
        gaps.append(tuple(domain.T0 + (origin + x - domain.T0) % period for x in (end, following)))
    return gaps


def move_seam(curve, gaps, previous, margin, tol):
    """Move the seam of a closed curve into the gaps, near the previous layer's.

    Without a previous seam the current one is kept if it is already in a gap,
    otherwise it goes to the middle of the longest gap. Returns the seam point.
    """
    pieces = []
    for a, b in gaps:
        piece = curve.Trim(a, b)
        length = piece.GetLength() if piece is not None else 0.0
        if length > 4 * tol:
            pieces.append((length, piece.Trim(rg.CurveEnd.Both, min(margin, length / 4.0))))
    if not pieces:
        return previous
    target = curve.PointAtStart if previous is None else previous
    seam, dist = min((closest(piece, target)[1:] for _length, piece in pieces), key=lambda c: c[1])
    if previous is None and dist > tol:
        seam = max(pieces, key=lambda p: p[0])[1].PointAtNormalizedLength(0.5)
    if seam.DistanceTo(curve.PointAtStart) > tol:
        curve.ChangeClosedCurveSeam(closest(curve, seam)[0])
    return seam


# --- inputs -----------------------------------------------------------------

doc = Rhino.RhinoDoc.ActiveDoc
tol = doc.ModelAbsoluteTolerance if doc is not None else 0.01

wall = _opt("brep", None)
wall = rs.coercebrep(wall) if wall is not None else None
if wall is None:
    raise io.ValidationError("brep is missing or is not a brep.")

lh = io.validate_scalar("layer_height", io.to_float("layer_height", _opt("layer_height", None)),
                        min_value=0, allow_zero=False)
base = read_plane(_opt("plane", rg.Plane.WorldXY))
offset = io.validate_scalar("start_offset", io.to_float("start_offset", _opt("start_offset", 0.0)),
                            min_value=0)
snap_limit = io.validate_scalar("max_snap", io.to_float("max_snap", _opt("max_snap", 2 * lh)),
                                min_value=0)
equalise = io.to_bool("equal_length", _opt("equal_length", True))
guides = [read_guide(name, base.ZAxis) for name in GUIDES]

box = wall.GetBoundingBox(base)  # in the coordinates of the base plane
bounds = (box.Min.Z, box.Max.Z)
count = int(math.floor((bounds[1] - bounds[0] - offset) / lh + 1e-6)) + 1
if count < 1:
    raise io.ValidationError("start_offset is higher than the brep.")
max_layers = _opt("layers", None)
if max_layers is not None:
    max_layers = io.validate_scalar("layers", io.to_float("layers", max_layers), min_value=1)
    count = min(count, int(max_layers))

# --- slicing ----------------------------------------------------------------

toolpaths, fronts, backs, snapped, report = [], [], [], [], []
failed, far, overlapping = [], [], []
previous_seam = None

for i in range(count):
    height = bounds[0] + offset + i * lh
    curves = slice_layer(wall, base, height, bounds, tol)
    level = rg.Plane(base.PointAt(0, 0, height), base.XAxis, base.YAxis)
    toolpaths.append(curves)
    fronts.append([])
    backs.append([])
    snapped.append([])
    if not curves:
        failed.append(i)
        report.append("Layer {}: no contour".format(i))
        continue

    targets = []
    for guide in guides:
        _ok, t = rg.Intersect.Intersection.LinePlane(guide, level)
        targets.append(guide.PointAt(t))

    lines, used, snaps = [], [], []
    for pair in (targets[:2], targets[2:]):
        # start and end always sit on the same curve: the nearest one to both
        hits = [[closest(curve, pt) for pt in pair] for curve in curves]
        k = min(range(len(curves)), key=lambda n: hits[n][0][2] + hits[n][1][2])
        start, end = hits[k]
        snapped[i].extend([start[1], end[1]])
        snaps.extend([start[2], end[2]])
        line, interval = None, None
        if start[1].DistanceTo(end[1]) > tol:
            line, interval = curve_portion(curves[k], start[0], end[0], tol)
        lines.append(line)
        used.append((k, interval))

    snap = max(snaps)
    if snap > snap_limit:
        far.append(i)
    if None in lines:
        failed.append(i)
        report.append("Layer {}: start and end of the {} line are the same point".format(
            i, "front" if lines[0] is None else "back"))
        continue

    # seam of the closed contours, outside the front and back lines
    for k in sorted(set(item[0] for item in used)):
        curve = curves[k]
        gaps = free_intervals(curve.Domain, [item[1] for item in used if item[0] == k])
        if gaps is None:
            overlapping.append(i)
        elif curve.IsClosed:
            seam = move_seam(curve, gaps, previous_seam if k == used[0][0] else None, lh, tol)
            if k == used[0][0]:
                previous_seam = seam

    lengths = [line.GetLength() for line in lines]
    difference = abs(lengths[0] - lengths[1])
    trim_note = "not trimmed"
    if equalise and difference > tol:
        longer = 0 if lengths[0] > lengths[1] else 1
        lines[longer] = lines[longer].Trim(rg.CurveEnd.Both, difference / 2.0)
        trim_note = "{} trimmed {:.2f} at each end".format(("front", "back")[longer], difference / 2.0)
    fronts[i].append(lines[0])
    backs[i].append(lines[1])
    report.append("Layer {}: front {:.2f}, back {:.2f}, {}, largest snap {:.2f}".format(
        i, lengths[0], lengths[1], trim_note, snap))


def warn(message, numbers):
    """One component warning naming the layers (branch numbers)."""
    if numbers:
        shown = ", ".join(str(n) for n in numbers[:15]) + (", ..." if len(numbers) > 15 else "")
        io.report_issue("{} ({} of {} layers): {}".format(message, len(numbers), count, shown),
                        level="warning", component=COMPONENT)


warn("No front and back line, see report", failed)
warn("A guide is more than {:g} from the contour".format(snap_limit), far)
warn("Front and back lines overlap, check the guides", overlapping)

toolpath = th.list_to_tree(toolpaths)
front_lines = th.list_to_tree(fronts)
back_lines = th.list_to_tree(backs)
guide_pts = th.list_to_tree(snapped)
