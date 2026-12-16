#! python3

import Rhino.Geometry as rg
import scriptcontext as sc
import rhinoscriptsyntax as rs
import math
import bisect

import geometrylib as gl
import iolib as io
import srflib as sl

# GH Python inputs:
curve: rg.Curve               # rail for sweep
width: float                  # filament width
height: float                 # filament height
subdivs: float                # corner subdivisions (will be forced to int)
section_tolerance: float      # max deviation tolerance for curve sampling
closed: bool                  # close loft
caps: int                     # 0 = none, 1 = flat end caps
# Optional inputs (mixing colour preview, see the section below):
# mixing_value: list[float]   # list access. 0..1 per toolpath point, 0 = 100 % E1,
#                             #   1 = 100 % E2 (as duet3d_delta.py). Not connected:
#                             #   plain mesh without colours, as before.
# colour_0: Color             # colour for 0 (E1). Default dodger blue.
# colour_1: Color             # colour for 1 (E2). Default tomato.
#                             #   Any format iolib.to_colour accepts (GH colour,
#                             #   "r,g,b", "#rrggbb", a colour name, ...).

# Output:
# a: rg.Mesh (filament sweep mesh, with vertex colours when mixing_value is connected)
#
# Mixing values and toolpath points: 1 value colours the whole filament; when
# the curve is a polyline with one value per vertex (a closed polyline may
# leave out the repeated end vertex) each value sits on its vertex; any other
# count is spread evenly along the curve (remark on the component). Colours
# are blended linearly between points; values outside 0..1 are clamped.

DEFAULT_COLOUR_0 = (255, 30, 144, 255)   # ARGB, dodger blue: 100 % E1
DEFAULT_COLOUR_1 = (255, 255, 99, 71)    # ARGB, tomato: 100 % E2

# --------------------- MeshLoft (inlined) ---------------------
class MeshLoft:
    def __init__(self, polylines, close_loft=False, cap_loft=0, colours=None):
        self.polylines = polylines
        self.close_loft = close_loft
        self.cap_loft = cap_loft
        self.colours = colours  # optional: one System.Drawing.Color per polyline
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
            for pl, colour in zip(self.polylines, self.colours):
                for _ in range(len(pl)):
                    mesh.VertexColors.Add(colour)
        if self.cap_loft:
            # flat caps
            for pl, colour_idx in ((self.polylines[0], 0), (self.polylines[-1], -1)):
                cap_mesh = rg.Mesh.CreateFromClosedPolyline(pl)
                if self.colours and cap_mesh is not None:
                    # cap takes the colour of its end section
                    cap_mesh.VertexColors.CreateMonotoneMesh(self.colours[colour_idx])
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
    """Divide curve by length/tolerance and return list of perpendicular frames."""
    length = crv.GetLength()
    count = max(int(round(length / tol)), 1)
    points = rs.DivideCurve(crv, count)
    frames = []
    for pt in points:
        ok, param = crv.ClosestPoint(pt)
        _, frame = crv.PerpendicularFrameAt(param)
        frames.append(frame)
    return frames

# --------------------- Mixing colours ---------------------
# PROMOTE TO LIBS (to evaluate): helpers below are local for now; suggested
# destination in brackets.

def _opt(var, default):
    """Value of an optional GH input, default when missing or not connected.
    Same helper as duet3d_delta._opt. [iolib]"""
    value = globals().get(var)
    return default if value is None or value == "" else value


def polyline_vertex_lengths(crv):
    """Cumulative vertex lengths when crv is a polyline, else None. [curvelib]"""
    ok, pline = crv.TryGetPolyline()
    if not ok:
        return None
    lengths = [0.0]
    for i in range(1, pline.Count):
        lengths.append(lengths[-1] + pline[i - 1].DistanceTo(pline[i]))
    return lengths


def value_positions(n_values, total_length, vertex_lengths=None, closed_crv=False):
    """Curve length of each mixing value: on the polyline vertices when the
    count matches, else evenly spread. Returns (positions, matched). [curvelib]"""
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
    """Value at a curve length, linear between neighbouring points. [geometrylib]"""
    if len(values) == 1 or length <= positions[0]:
        return values[0]
    if length >= positions[-1]:
        return values[-1]
    i = bisect.bisect_right(positions, length) - 1
    span = positions[i + 1] - positions[i]
    if span <= 0:
        return values[i + 1]
    return gl.lerp(values[i], values[i + 1], (length - positions[i]) / span)


def frame_lengths(crv, frames):
    """Curve length at the origin of each frame. [curvelib]"""
    t0 = crv.Domain.T0
    lengths = []
    for frame in frames:
        ok, param = crv.ClosestPoint(frame.Origin)
        lengths.append(crv.GetLength(rg.Interval(t0, param)) if param > t0 else 0.0)
    return lengths


def section_colours(crv, frames):
    """One System.Drawing.Color per section from the optional mixing inputs,
    or None when mixing_value is not connected."""
    component = ghenv.Component
    values = [io.to_float("mixing_value", v)
              for v in io.as_list(_opt("mixing_value", None)) if v is not None]
    if not values:
        return None
    if any(v < 0 or v > 1 for v in values):
        io.report_issue("mixing_value outside 0..1 was clamped.",
                        level="warning", component=component)
    values = [gl.minmaxcap(0.0, 1.0, v) for v in values]
    vertex_lengths = polyline_vertex_lengths(crv)
    positions, matched = value_positions(len(values), crv.GetLength(),
                                         vertex_lengths, crv.IsClosed)
    if vertex_lengths and not matched and len(values) > 1:
        io.report_issue(
            "mixing_value has {} values but the polyline has {} vertices: "
            "values spread evenly along the curve.".format(len(values), len(vertex_lengths)),
            level="remark", component=component)
    stops = [io.to_colour("colour_0", _opt("colour_0", DEFAULT_COLOUR_0)),
             io.to_colour("colour_1", _opt("colour_1", DEFAULT_COLOUR_1))]
    return [sl.argb_to_color(sl.gradient_colour(stops, value_at(positions, values, l)))
            for l in frame_lengths(crv, frames)]

# --------------------- Main ---------------------

def main():
    crv = rs.coercecurve(curve)
    if not crv:
        raise ValueError("Invalid curve input")
    fillet_count = int(subdivs)
    profile = create_rounded_rectangle(width, height, fillet_count)
    frames = sample_frames(crv, section_tolerance)
    # orient sections
    sections = []
    for frame in frames:
        pl = rg.Polyline(profile)
        pl.Transform(rg.Transform.PlaneToPlane(rg.Plane.WorldXY, frame))
        sections.append(pl)
    # optional mixing colours
    colours = section_colours(crv, frames)
    # mesh loft
    loft = MeshLoft(sections, close_loft=closed, cap_loft=caps, colours=colours)
    return loft.mesh

# execute and output
a = main()
