#! python3

"""Grasshopper script: mixing values -> colours, one per value.

Put it in front of the `colours` input of filament_points.py (or of
filament_mesh.py) to preview a mixing extruder. Same convention as
duet3d_delta.py: 0 = 100 % E1 (colour_0), 1 = 100 % E2 (colour_1), values in
between are blended linearly (srflib.gradient_colour).

Inputs:
    mixing_value: mixing ratio per point, 0..1 (float, list access). Values
        outside 0..1 are clamped with a warning.
    colour_0: optional. Colour for 0 (E1), any format iolib.to_colour reads.
        Default dodger blue.
    colour_1: optional. Colour for 1 (E2). Default tomato.
Output:
    colours: one System.Drawing.Color per mixing value.
"""

__author__ = "jose hernandez vargas"
__version__ = "2026-12-22"

import geometrylib as gl
import iolib as io
import srflib as sl

ghenv.Component.Name = "Mixing colours"
COMPONENT = ghenv.Component

DEFAULT_COLOUR_0 = (255, 30, 144, 255)   # ARGB, dodger blue: 100 % E1
DEFAULT_COLOUR_1 = (255, 255, 99, 71)    # ARGB, tomato: 100 % E2


# PROMOTE TO LIBS (to evaluate): local helper, suggested destination in brackets.
def _opt(var, default):
    """Value of an optional GH input, default when missing or not connected.
    Same helper as duet3d_delta._opt. [iolib]"""
    value = globals().get(var)
    return default if value is None or value == "" else value


values = [io.to_float("mixing_value", v)
          for v in io.as_list(_opt("mixing_value", None)) if v is not None]
if not values:
    io.report_issue("No mixing_value connected.", level="warning", component=COMPONENT)
if any(v < 0 or v > 1 for v in values):
    io.report_issue("mixing_value outside 0..1 was clamped.", level="warning", component=COMPONENT)

stops = [io.to_colour("colour_0", _opt("colour_0", DEFAULT_COLOUR_0)),
         io.to_colour("colour_1", _opt("colour_1", DEFAULT_COLOUR_1))]
colours = [sl.argb_to_color(sl.gradient_colour(stops, gl.minmaxcap(0.0, 1.0, v))) for v in values]
