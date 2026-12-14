#! python3

"""Grasshopper script: filament preview mesh coloured by a mixing value.

New version of filament_mesh.py (which is left as it is). It sweeps the same
rounded-rectangle section along a toolpath curve into a mesh, and adds vertex
colours that show the mixing extruder ratio along the path.

Mixing convention (as scripts/duet3d_delta.py): mixing_value 0 = 100 % E1,
1 = 100 % E2, 0.25 = E1:0.75 E2:0.25. Here 0 is shown with colour_0 and 1 with
colour_1; values in between are blended through the gradient.

Inputs:
    curve: rail for the sweep (Curve, item access).
    width: filament width (float).
    height: filament height (float).
    subdivs: corner subdivisions (float, forced to int).
    section_tolerance: spacing of the sweep sections along the curve (float).
    closed: close the loft (bool).
    caps: 0 = none, 1 = flat end caps (int).
    mixing_value: optional. Mixing ratio 0..1 per toolpath point (float,
        list access). Accepted lengths:
          1 value          the whole filament has one colour.
          vertex count     when the curve is a polyline, one value per vertex
                           (a closed polyline may leave out the repeated end
                           vertex). Use this with your own points or with the
                           exporter's `points` / `mix` outputs.
          any other count  the values are spread evenly along the curve, as
                           points divided at an even step would be. A remark
                           says so when the curve is a polyline with a
                           different vertex count.
        Between points the value is interpolated linearly. Values outside 0..1
        are clamped with a warning. Not connected: the mesh has no colours,
        as filament_mesh.py.
    colour_0: optional. Colour for mixing_value 0, 100 % E1 (Colour, or text
        "r,g,b" / "#rrggbb" / a colour name). Default dodger blue.
    colour_1: optional. Colour for mixing_value 1, 100 % E2. Default tomato.
    colour_mid: optional. Extra gradient stops between colour_0 and colour_1,
        evenly spaced (Colour list, list access). E.g. one white stop puts
        white at 0.5.
Output:
    a: filament sweep mesh (rg.Mesh), with vertex colours when mixing_value
       is connected.
    mix: the mixing value used at each sweep section (float list).
"""

__author__ = "jose hernandez vargas"
__version__ = "2026-12-14"

import bisect
import math

import Rhino.Geometry as rg
import rhinoscriptsyntax as rs
import System.Drawing as sd

import iolib as io

# GH Python inputs:
curve: rg.Curve               # rail for sweep
width: float                  # filament width
height: float                 # filament height
subdivs: float                # corner subdivisions (will be forced to int)
section_tolerance: float      # max deviation tolerance for curve sampling
closed: bool                  # close loft
caps: int                     # 0 = none, 1 = flat end caps
# mixing_value: list[float]   # optional, 0..1 per toolpath point
# colour_0, colour_1: Color   # optional, gradient ends
# colour_mid: list[Color]     # optional, extra gradient stops

# Output:
# a: rg.Mesh (filament sweep mesh)
# mix: list[float] (mixing value per sweep section)

COMPONENT = ghenv.Component

DEFAULT_COLOUR_0 = (255, 30, 144, 255)   # ARGB, dodger blue: 100 % E1
DEFAULT_COLOUR_1 = (255, 255, 99, 71)    # ARGB, tomato: 100 % E2

# --------------------- MeshLoft (inlined) ---------------------
class MeshLoft:
    def __init__(self, polylines, close_loft=False, cap_loft=0, colours=None):
        """colours: optional, one ARGB tuple per polyline (section)."""
        self.polylines = polylines
        self.close_loft = close_loft
        self.cap_loft = cap_loft
        self.colours = colours
        self.mesh = self._build_mesh()

    def _build_mesh(self):
        # flatten vertices
        verts = [pt for pl in self.polylines for pt in pl]
        # build faces
        faces = []
        count = len(self.polylines[0])
        num = len(self.polylines)
        for i in range(num - 1 + int(self.close_loft)):
            i_next = (i + 1) % num
            for j in range(count - 1):
                v1 = i * count + j
                v2 = i * count + j + 1
                v3 = i_next * count + j + 1
                v4 = i_next * count + j
                faces.append((v1, v2, v3, v4))
        mesh = rg.Mesh()
        for v in verts:
            mesh.Vertices.Add(v)
        for f in faces:
            mesh.Faces.AddFace(*f)
        if self.colours:
            for pl, argb in zip(self.polylines, self.colours):
                colour = sd.Color.FromArgb(*argb)
                for _ in range(len(pl)):
                    mesh.VertexColors.Add(colour)
        if self.cap_loft:
            # flat caps, coloured like their section
            ends = ((self.polylines[0], 0), (self.polylines[-1], -1))
            for pl, idx in ends:
                cap_mesh = rg.Mesh.CreateFromClosedPolyline(pl)
                if cap_mesh is None:
                    continue
                if self.colours:
                    cap_mesh.VertexColors.CreateMonotoneMesh(
                        sd.Color.FromArgb(*self.colours[idx]))
                mesh.Append(cap_mesh)
        mesh.Normals.ComputeNormals()
        mesh.Compact()
        return mesh

# --------------------- Sweep Functions ---------------------

def create_rounded_rectangle(width, height, subdivs):
    """
    Port of the rhinoscriptsyntax rounded_rectangle: uses only RhinoCommon.
    subdivisions: number of segments per corner fillet.
    If subdivisions == 0, returns a sharp rectangle.
    Returns: rg.Polyline
    """
    if subdivs < 0:
        raise ValueError("subdivs cannot be negative")
    sub = int(subdivs)
    half_w = width * 0.5
    half_h = height * 0.5
    pts = []
    # sharp rectangle
    if sub == 0:
        rect = [
            rg.Point3d( half_w,  half_h, 0),
            rg.Point3d(-half_w,  half_h, 0),
            rg.Point3d(-half_w, -half_h, 0),
            rg.Point3d( half_w, -half_h, 0),
        ]
        pts.extend(rect)
        pts.append(pts[0])
        return rg.Polyline(pts)
    # fillet radius = half height
    radius = half_h
    # compute corner centers offset by radius
    centers = [
        ( half_w - radius,  half_h - radius, 0),  # top right
        (-half_w + radius,  half_h - radius, 0),  # top left
        (-half_w + radius, -half_h + radius, 0),  # bottom left
        ( half_w - radius, -half_h + radius, 0),  # bottom right
    ]
    # arc angles in radians
    arc_bases = [
        (0,   math.pi/2),    # top right
        (math.pi/2, math.pi), # top left
        (math.pi, 3*math.pi/2),# bottom left
        (3*math.pi/2, 2*math.pi) # bottom right
    ]
    # sample each corner arc
    for idx in range(4):
        cx, cy, cz = centers[idx]
        a_start, a_end = arc_bases[idx]
        for j in range(sub + 1):
            t = j / float(sub)
            ang = (1 - t) * a_start + t * a_end
            x = cx + radius * math.cos(ang)
            y = cy + radius * math.sin(ang)
            pts.append(rg.Point3d(x, y, cz))
    pts.append(pts[0])
    return rg.Polyline(pts)


def sample_frames(crv, tol):
    """Divide curve by length/tolerance and return list of perpendicular frames
    and the curve length at each frame."""
    length = crv.GetLength()
    count = max(int(round(length / tol)), 1)
    points = rs.DivideCurve(crv, count)
    t0 = crv.Domain.T0
    frames = []
    lengths = []
    for pt in points:
        ok, param = crv.ClosestPoint(pt)
        _, frame = crv.PerpendicularFrameAt(param)
        frames.append(frame)
        lengths.append(crv.GetLength(rg.Interval(t0, param)) if param > t0 else 0.0)
    return frames, lengths

# --------------------- Colour Functions (no Rhino calls) ---------------------

def parse_colour(value, default):
    """Colour input -> ARGB tuple of ints.

    Accepts a System.Drawing.Color (anything with R, G, B), a tuple/list of
    3 (RGB) or 4 (ARGB) numbers, text "r,g,b", "a,r,g,b", "#rrggbb" or a
    colour name. None or "" -> default.
    """
    if value is None or value == "":
        return tuple(default)
    if all(hasattr(value, ch) for ch in ("R", "G", "B")):
        alpha = getattr(value, "A", 255)
        return (int(alpha), int(value.R), int(value.G), int(value.B))
    if isinstance(value, str):
        text = value.strip()
        if text.startswith("#") and len(text) in (7, 9):
            raw = [int(text[i:i + 2], 16) for i in range(1, len(text), 2)]
            return tuple(raw) if len(raw) == 4 else (255,) + tuple(raw)
        if "," in text:
            value = [float(v) for v in text.split(",")]
        else:
            named = sd.Color.FromName(text)
            if named.IsKnownColor:
                return (int(named.A), int(named.R), int(named.G), int(named.B))
            raise io.ValidationError("Unknown colour {!r}.".format(value))
    nums = [int(round(float(v))) for v in value]
    if len(nums) == 3:
        nums = [255] + nums
    if len(nums) != 4:
        raise io.ValidationError("A colour needs 3 or 4 numbers (got {!r}).".format(value))
    return tuple(max(0, min(255, n)) for n in nums)


def gradient_colour(stops, t):
    """Colour at t (0..1) on evenly spaced ARGB stops, blended linearly."""
    t = max(0.0, min(1.0, float(t)))
    if len(stops) == 1:
        return tuple(stops[0])
    pos = t * (len(stops) - 1)
    i = min(int(pos), len(stops) - 2)
    f = pos - i
    a, b = stops[i], stops[i + 1]
    return tuple(int(round(ca + (cb - ca) * f)) for ca, cb in zip(a, b))


def value_positions(n_values, total_length, vertex_lengths=None, closed_crv=False):
    """Curve length of each mixing value.

    vertex_lengths: cumulative lengths of the polyline vertices when the curve
    is a polyline, else None. Returns (positions, matched) where matched is
    True when the values were matched to the vertices.
    """
    if vertex_lengths:
        if n_values == len(vertex_lengths):
            return list(vertex_lengths), True
        # closed polyline given without the repeated end vertex
        if closed_crv and n_values == len(vertex_lengths) - 1:
            return list(vertex_lengths[:-1]), True
    if n_values == 1:
        return [0.0], False
    step = total_length / float(n_values - 1)
    return [i * step for i in range(n_values)], False


def value_at(positions, values, length):
    """Mixing value at a curve length, linear between neighbouring points."""
    if len(values) == 1 or length <= positions[0]:
        return values[0]
    if length >= positions[-1]:
        return values[-1]
    i = bisect.bisect_right(positions, length) - 1
    span = positions[i + 1] - positions[i]
    if span <= 0:
        return values[i + 1]
    f = (length - positions[i]) / span
    return values[i] + (values[i + 1] - values[i]) * f


def polyline_vertex_lengths(crv):
    """Cumulative vertex lengths when crv is a polyline, else None."""
    ok, pline = crv.TryGetPolyline()
    if not ok:
        return None
    lengths = [0.0]
    for i in range(1, pline.Count):
        lengths.append(lengths[-1] + pline[i - 1].DistanceTo(pline[i]))
    return lengths

# --------------------- Inputs ---------------------

def _opt(var, default):
    """Value of an optional GH input, default when missing or not connected."""
    value = globals().get(var)
    return default if value is None or value == "" else value


def read_mixing_values():
    values = [io.to_float("mixing_value", v)
              for v in io.as_list(_opt("mixing_value", None)) if v is not None]
    if any(v < 0 or v > 1 for v in values):
        io.report_issue("mixing_value outside 0..1 was clamped.",
                        level="warning", component=COMPONENT)
    return [max(0.0, min(1.0, v)) for v in values]


def read_stops():
    first = parse_colour(_opt("colour_0", None), DEFAULT_COLOUR_0)
    last = parse_colour(_opt("colour_1", None), DEFAULT_COLOUR_1)
    mids = [parse_colour(c, DEFAULT_COLOUR_0)
            for c in io.as_list(_opt("colour_mid", None)) if c is not None and c != ""]
    return [first] + mids + [last]

# --------------------- Main ---------------------

def main():
    crv = rs.coercecurve(curve)
    if not crv:
        raise ValueError("Invalid curve input")
    fillet_count = int(subdivs)
    profile = create_rounded_rectangle(width, height, fillet_count)
    frames, frame_lengths = sample_frames(crv, section_tolerance)
    # orient sections
    sections = []
    for frame in frames:
        pl = rg.Polyline(profile)
        pl.Transform(rg.Transform.PlaneToPlane(rg.Plane.WorldXY, frame))
        sections.append(pl)

    # mixing colours per section
    colours = None
    section_mix = []
    values = read_mixing_values()
    if values:
        vertex_lengths = polyline_vertex_lengths(crv)
        positions, matched = value_positions(
            len(values), crv.GetLength(), vertex_lengths, crv.IsClosed)
        if vertex_lengths and not matched and len(values) > 1:
            io.report_issue(
                "mixing_value has {} values but the polyline has {} vertices: "
                "values spread evenly along the curve.".format(len(values), len(vertex_lengths)),
                level="remark", component=COMPONENT)
        stops = read_stops()
        section_mix = [value_at(positions, values, l) for l in frame_lengths]
        colours = [gradient_colour(stops, v) for v in section_mix]

    # mesh loft
    loft = MeshLoft(sections, close_loft=closed, cap_loft=caps, colours=colours)
    return loft.mesh, section_mix

# execute and output
a, mix = main()
