#! python3

"""Grasshopper script: points + per-point values -> inputs for filament_mesh.py.

Wire it in between your toolpath points and filament_mesh.py: `curve`, `width`,
`height` and `colours` connect to the inputs of the same name. Every value then
sits on its own vertex of the polyline.

Inputs:
    points: toolpath points in print order (Point3d or point ids, list access).
    width: optional. Filament width, 1 value or 1 per point (float, list access).
    height: optional. Filament height, 1 value or 1 per point (float, list access).
    colours: optional. 1 colour or 1 per point (list access), in any format
        iolib.to_colour reads (GH colour, "r,g,b", "#rrggbb", colour name, ...).
        For mixing values, put mixing_colours.py in front of this input.
Output:
    curve: polyline through the points (rg.PolylineCurve).
    width, height: one value per vertex, or None when not connected.
    colours: one System.Drawing.Color per vertex, or None when not connected.

Consecutive repeated points are merged (the first one's values are kept), so
the lists always match the polyline's vertices. A value list that is neither
1 long nor 1 per point is an error naming the input.
"""

__author__ = "jose hernandez vargas"
__version__ = "2026-12-22"

import Rhino.Geometry as rg
import rhinoscriptsyntax as rs

import iolib as io
import srflib as sl

ghenv.Component.Name = "Filament points"
COMPONENT = ghenv.Component

DUPLICATE_TOL = 1e-6  # points closer than this are the same point


# PROMOTE TO LIBS (to evaluate): local helper, suggested destination in brackets.
def _opt(var, default):
    """Value of an optional GH input, default when missing or not connected.
    Same helper as duet3d_delta._opt. [iolib]"""
    value = globals().get(var)
    return default if value is None or value == "" else value


pts = [rs.coerce3dpoint(p, True) for p in io.as_list(_opt("points", None)) if p is not None]
if len(pts) < 2:
    raise io.ValidationError("points needs at least 2 points (got {}).".format(len(pts)))
count = len(pts)

widths = [io.to_float("width", v) for v in io.match_count("width", _opt("width", None), count)]
heights = [io.to_float("height", v) for v in io.match_count("height", _opt("height", None), count)]
colour_values = [io.to_colour("colours", c)
                 for c in io.match_count("colours", _opt("colours", None), count)]

# merge consecutive repeated points, keeping the first point's values
keep = [0] + [i for i in range(1, count) if pts[i].DistanceTo(pts[i - 1]) > DUPLICATE_TOL]
if len(keep) < count:
    io.report_issue("{} repeated point(s) merged.".format(count - len(keep)),
                    level="remark", component=COMPONENT)
if len(keep) < 2:
    raise io.ValidationError("points are all at the same position.")

curve = rg.PolylineCurve([pts[i] for i in keep])
width = [widths[i] for i in keep] if widths else None
height = [heights[i] for i in keep] if heights else None
colours = [sl.argb_to_color(colour_values[i]) for i in keep] if colour_values else None
