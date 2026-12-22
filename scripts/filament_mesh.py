#! python3

import Rhino.Geometry as rg
import scriptcontext as sc
import rhinoscriptsyntax as rs
import math

import curvelib as cl
import geometrylib as gl
import iolib as io
import srflib as sl

# GH Python inputs:
curve: rg.Curve               # rail for sweep
width: float                  # filament width: 1 value, or 1 per polyline vertex (list access)
height: float                 # filament height: 1 value, or 1 per polyline vertex (list access)
subdivs: float                # corner subdivisions (will be forced to int)
section_tolerance: float      # max deviation tolerance for curve sampling
closed: bool                  # close loft
caps: int                     # 0 = none, 1 = flat end caps
# colours: list[Color]        # optional, list access: 1 colour, or 1 per polyline
#                             #   vertex, in any format iolib.to_colour reads.
#                             #   Not connected: mesh without colours, as before.
#
# Per-vertex values (width, height, colours) sit on the vertices when the curve
# is a polyline with one value per vertex (a closed polyline may leave out its
# repeated end vertex); any other count is spread evenly along the curve (remark
# on the component). Between vertices they are blended linearly. Build the
# curve and lists with filament_points.py; mixing values become colours with
# mixing_colours.py.

# Output:
# a: rg.Mesh (filament sweep mesh, with vertex colours when colours is connected)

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

# --------------------- Per-vertex values ---------------------
# PROMOTE TO LIBS (to evaluate): local helpers, suggested destination in brackets.

def _opt(var, default):
    """Value of an optional GH input, default when missing or not connected.
    Same helper as duet3d_delta._opt. [iolib]"""
    value = globals().get(var)
    return default if value is None or value == "" else value


def frame_lengths(crv, frames):
    """Curve length at the origin of each frame. [curvelib]"""
    t0 = crv.Domain.T0
    lengths = []
    for frame in frames:
        ok, param = crv.ClosestPoint(frame.Origin)
        lengths.append(crv.GetLength(rg.Interval(t0, param)) if param > t0 else 0.0)
    return lengths


def per_section(name, values, crv, lengths):
    """Per-vertex values -> one value per section (at the given curve lengths),
    or None when there are no values. [curvelib]"""
    if not values:
        return None
    if len(values) == 1:
        return [values[0]] * len(lengths)
    vertex_lengths = cl.polyline_vertex_lengths(crv)
    positions, matched = cl.value_positions(len(values), crv.GetLength(),
                                            vertex_lengths, crv.IsClosed)
    if vertex_lengths and not matched:
        io.report_issue(
            "{} has {} values but the polyline has {} vertices: values spread "
            "evenly along the curve.".format(name, len(values), len(vertex_lengths)),
            level="remark", component=ghenv.Component)
    return [gl.value_at(positions, values, l) for l in lengths]

# --------------------- Main ---------------------

def main():
    crv = rs.coercecurve(curve)
    if not crv:
        raise ValueError("Invalid curve input")
    fillet_count = int(subdivs)
    widths = [io.to_float("width", w) for w in io.as_list(width) if w is not None]
    heights = [io.to_float("height", h) for h in io.as_list(height) if h is not None]
    if not widths or not heights:
        raise ValueError("width and height need at least one value")
    colour_values = [io.to_colour("colours", c)
                     for c in io.as_list(_opt("colours", None)) if c is not None and c != ""]
    frames = sample_frames(crv, section_tolerance)
    lengths = frame_lengths(crv, frames) if len(widths) > 1 or len(heights) > 1 or colour_values else []
    if len(widths) == 1 and len(heights) == 1:
        # constant section, as before
        profiles = [create_rounded_rectangle(widths[0], heights[0], fillet_count)] * len(frames)
    else:
        profiles = [create_rounded_rectangle(w, h, fillet_count) for w, h in
                    zip(per_section("width", widths, crv, lengths),
                        per_section("height", heights, crv, lengths))]
    colours = per_section("colours", colour_values, crv, lengths)
    if colours:
        colours = [sl.argb_to_color([round(c) for c in argb]) for argb in colours]
    # orient sections
    sections = []
    for frame, profile in zip(frames, profiles):
        pl = rg.Polyline(profile)
        pl.Transform(rg.Transform.PlaneToPlane(rg.Plane.WorldXY, frame))
        sections.append(pl)
    # mesh loft
    loft = MeshLoft(sections, close_loft=closed, cap_loft=caps, colours=colours)
    return loft.mesh

# execute and output
a = main()
