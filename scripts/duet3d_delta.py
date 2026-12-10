#! python3

"""Grasshopper script: toolpath curves -> G-code for a Duet3D delta (RepRapFirmware).

Replaces the legacy DeltaGcode_single.py and DeltaGcode_double.py components
with one exporter and three extrusion modes:

    single  one tool (T0), as DeltaGcode_single.py.
    double  two tools switched per curve from a stacking pattern (T0/T1),
            with Y offset compensation, reversed T1 paths and base layers on
            T0, as DeltaGcode_double.py.
    mixing  one mixing tool whose first drive (E0, the mixing screw) always
            runs at 1 and whose two feeders follow a per-point mixing_value:
            E1 = 1 - v, E2 = v. 0.25 -> M567 P0 E1:0.75:0.25.

The start and end tunes (M300 F4, G4, C5, A4) are played in every mode.

Machine setup expected in config.g (not written by this script):
    mixing: a tool with three drives, mixing screw first, e.g.
            M563 P0 D0:1:2 H1 S"Mixing"
    double: tools T0 and T1. Their Y offset is applied here (tool_offset),
            so do not also set it with G10 Pn Y... in config.g.
RepRapFirmware multiplies a move's E by each drive's M567 ratio. With E0 at 1
the ratios add up to 2: E0 gets the full E, E1 + E2 share it. G10/G11
retract and prime every drive of the tool regardless of the ratios.

Inputs:
    toolpath: toolpath curves in print order (Curve, list access).
    nozzle: nozzle size in mm (float).
    height: layer height in mm (float).
    E: extrusion multiplier (float).
    F: print speed in mm/min (float).
    name: output file name (str).
    write: save the file when True (bool).
    mode: "single" (default), "double" or "mixing" (str, or 0 / 1 / 2).
    step: optional. Point spacing in mm when dividing the curves (float).
          Default 1 (as the legacy scripts). 0 = use the vertices of
          polylines as they are (non-polylines are divided at 1 mm), which
          lets mixing_value line up exactly with points you made yourself.
    mixing_value: mixing mode only (float, list access). 0 = 100 % E1,
          1 = 100 % E2. One value for the whole print, one per curve, or one
          per point (total number of points after division, see `points`).
    mix_tool: optional. Tool number of the mixing tool (int). Default 0.
    mix_step: optional. Mixing values are rounded to this step and M567 is
          only written when the rounded ratio changes (float). Default 0.01.
    tool: optional. Start tool written in the header (int). Default 0
          (mix_tool in mixing mode).
    stacking: double mode. Run-length tool pattern (str of digits): "21"
          = 2 curves on T0, 1 curve on T1, repeated. Default "1".
    tool_offset: optional, double mode. Y shift in mm: T0 gets +offset,
          T1 gets -offset (float). Default 22.
    base_layers: optional. Number of first curves that always start with a
          slow G1 move (and, in double mode, print on T0) (int). Default 9 in
          double mode (the legacy `index <= 8`), 0 otherwise.
    z_offset: optional. Added to every Z (float). Default `height` in
          double mode (legacy), 0 otherwise.
    flow_divisor: optional. flow = nozzle * height / (flow_divisor * pi)
          per mm (float). Default 1 in double mode, 10 otherwise, as the
          legacy scripts.
    clean_line: optional. Nozzle cleaning path (Curve). Visited every
          clean_freq curves.
    clean_freq: optional. Clean every n curves (int). Default 0 = never.
    close_loops: optional. Return to the start point of closed curves with an
          extruding move (bool). Default True. Only for divided curves
          (step > 0): with step 0 polyline vertices are used as they are.
    home: optional. Write G28 before the print (bool). Default True.
    metadata: optional. When True, settings stored in sc.sticky["metadata"]
          are written to the header and code/stacking go in the file name.
    destination: optional. Output folder. Default: the .gh file's folder.
    machine: optional. Machine profile id or .json path. Default "duet3d_delta".
Output:
    a: header lines.
    c: G-code body lines.
    d: footer lines.
    preview: polyline through all printed points.
    points: the printed points (machine coordinates).
    mix: mixing value per printed point (mixing mode), else empty.
"""

__author__ = "jose hernandez vargas"
__version__ = "2026-12-10"

import math
import os

import rhinoscriptsyntax as rs

import curvelib as cl
import gcodelib as gcl
import geometrylib as gl
import iolib as io

ghenv.Component.Name = "Duet3D delta gcode exporter"
COMPONENT = ghenv.Component

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

MODES = ("single", "double", "mixing")

# start/end tune: (frequency Hz, duration ms) = F4, G4, C5, A4
TUNE = ((349.22, 500), (392, 250), (523.25, 250), (440, 250))

F_TRAVEL = 3000  # legacy F0
DECIMALS = 3  # 1 micron, as the legacy scripts
CLEAN_STEP = 2.0  # spacing of the cleaning path points
CLEAN_LIFT = 20.0  # safe height above the cleaning path

# legacy per-mode settings, each can be overridden by its input
MODE_DEFAULTS = {
    "single": {"flow_divisor": 10.0, "base_layers": 0, "z_offset": 0.0},
    "double": {"flow_divisor": 1.0, "base_layers": 9, "z_offset": None},  # None -> height
    "mixing": {"flow_divisor": 10.0, "base_layers": 0, "z_offset": 0.0},
}


# ---------------------------------------------------------------------------
# PROMOTE TO LIBS
# General-purpose helpers written for this script that are not tied to it.
# Suggested destination in brackets. Move them, then replace the definitions
# here with imports (grep scripts/ for the names first, see AGENTS.md 2.3).
# ---------------------------------------------------------------------------

def fmt_number(value, decimals=DECIMALS):
    """Plain decimal text without trailing zeros: 1.0 -> "1", 0.250 -> "0.25". [gcodelib]"""
    text = "{:.{}f}".format(float(value), decimals).rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def gcode_move(g, pt, f=None, e=None, decimals=DECIMALS):
    """G0/G1 line with a set precision, F before XYZ as the legacy delta files:
    "G1 F1200 X1.000 Y2.000 Z0.500 E3.142". [gcodelib: gcodeline only has
    1 decimal, too coarse for paste extrusion; add a `decimals` argument there
    and this becomes a call to it]"""
    line = "G{}".format(int(g))
    if f is not None:
        line += " F" + fmt_number(f)
    line += " X{0:.{3}f} Y{1:.{3}f} Z{2:.{3}f}".format(pt[0], pt[1], pt[2], decimals)
    if e is not None:
        line += " E{:.{}f}".format(float(e), decimals)
    return line


def tune_lines(notes=TUNE):
    """M300 beep + G4 wait per (frequency, ms) note. [gcodelib]"""
    lines = []
    for freq, ms in notes:
        lines.append("M300 S{} P{}".format(fmt_number(freq, 2), int(ms)))
        lines.append("G4 P{}".format(int(ms)))
    return lines


def mixing_ratios(value, screw=1.0, step=None):
    """Mixing value 0..1 -> (E0, E1, E2) = (screw, 1 - v, v).

    0 is 100 % E1, 1 is 100 % E2; E0 (the mixing screw) is constant. The value
    is clamped to 0..1 and, when step is given, rounded to it. [gcodelib]
    """
    v = gl.minmaxcap(0.0, 1.0, float(value))
    if step:
        v = gl.minmaxcap(0.0, 1.0, round(v / step) * step)
    return (float(screw), 1.0 - v, v)


def m567_line(tool, ratios):
    """RepRapFirmware tool mix ratio: M567 P0 E1:0.75:0.25. [gcodelib]"""
    return "M567 P{} E{}".format(int(tool), ":".join(fmt_number(r) for r in ratios))


def run_length_bools(pattern):
    """Digit string -> alternating run lengths of False/True:
    "21" -> [False, False, True]. [geometrylib, next to normalize_pattern]"""
    pattern = str(pattern).strip()
    if not pattern or not pattern.isdigit() or int(pattern) == 0:
        raise io.ValidationError(
            "stacking must be a string of digits such as '21' (got {!r}).".format(pattern))
    bools, value = [], False
    for char in pattern:
        bools.extend([value] * int(char))
        value = not value
    return bools


def values_per_point(values, counts, name="values"):
    """Spread a list of values over groups of points.

    counts: number of points in each group. values may hold 1 value (all
    points), one per group, or one per point. Returns one list per group.
    [iolib]
    """
    total = sum(counts)
    if len(values) == 1:
        return [[values[0]] * n for n in counts]
    if len(values) == len(counts) and len(values) != total:
        return [[v] * n for v, n in zip(values, counts)]
    if len(values) == total:
        out, i = [], 0
        for n in counts:
            out.append(list(values[i:i + n]))
            i += n
        return out
    raise io.ValidationError(
        "{} has {} values: give 1, one per curve ({}) or one per point ({}).".format(
            name, len(values), len(counts), total))


def curve_points(crv, step, close=True):
    """Points along a curve: about `step` mm apart (both ends included), or
    the polyline vertices when step <= 0. With close=True closed curves end
    on their start point. [curvelib]"""
    if step > 0:
        pts = list(cl.divide_crv_equal(crv, step))
    else:
        pts = list(gcl.curve_to_points(crv, 1.0))
    if close and pts and rs.IsCurveClosed(crv) and rs.Distance(pts[0], pts[-1]) > 1e-6:
        pts.append(pts[0])
    return pts


def cleaning_lines(points, feed=F_TRAVEL, lift=CLEAN_LIFT):
    """Travel to a cleaning path at a safe height, follow it, lift and
    return to the centre. [gcodelib]"""
    if not points:
        return []
    first, last = points[0], points[-1]
    lines = [";cleaning start",
             gcode_move(0, (0, 0, first[2] + lift), f=feed),
             gcode_move(0, (first[0], first[1], first[2] + lift), f=feed)]
    lines += [gcode_move(0, pt, f=feed) for pt in points]
    lines += [gcode_move(0, (last[0], last[1], last[2] + lift), f=feed),
              gcode_move(0, (0, 0, last[2] + lift), f=feed),
              ";cleaning end"]
    return lines


# ---------------------------------------------------------------------------
# Inputs
# ---------------------------------------------------------------------------

def _opt(var, default):
    """Value of an optional GH input, default when missing or not connected."""
    value = globals().get(var)
    return default if value is None or value == "" else value


mode = str(_opt("mode", "single")).strip().lower()
mode = {"0": "single", "1": "double", "2": "mixing"}.get(mode, mode)
if mode not in MODES:
    raise io.ValidationError("mode must be one of {} (got {!r}).".format(", ".join(MODES), mode))
defaults = MODE_DEFAULTS[mode]

curves = [c for c in io.as_list(_opt("toolpath", None)) if c is not None]
if not curves:
    io.report_issue("No toolpath connected.", level="warning", component=COMPONENT)

nozzle = io.to_float("nozzle", nozzle)
height = io.to_float("height", height)
E = io.to_float("E", E)
F = io.to_float("F", F)
name = str(_opt("name", "delta"))
write = io.to_bool("write", _opt("write", False))
step = io.to_float("step", _opt("step", 1.0))
home = io.to_bool("home", _opt("home", True))
close_loops = io.to_bool("close_loops", _opt("close_loops", True))
flow_divisor = io.to_float("flow_divisor", _opt("flow_divisor", defaults["flow_divisor"]))
base_layers = int(io.to_float("base_layers", _opt("base_layers", defaults["base_layers"])))
z_offset = _opt("z_offset", defaults["z_offset"])
z_offset = height if z_offset is None else io.to_float("z_offset", z_offset)
mix_tool = int(io.to_float("mix_tool", _opt("mix_tool", 0)))
mix_step = io.to_float("mix_step", _opt("mix_step", 0.01))
start_tool = int(io.to_float("tool", _opt("tool", mix_tool if mode == "mixing" else 0)))
tool_offset = io.to_float("tool_offset", _opt("tool_offset", 22.0))
clean_line = _opt("clean_line", None)
clean_freq = int(io.to_float("clean_freq", _opt("clean_freq", 0)))
profile = gcl.load_machine_properties(str(_opt("machine", "duet3d_delta")))

io.validate_scalar("nozzle", nozzle, min_value=0, allow_zero=False)
io.validate_scalar("height", height, min_value=0, allow_zero=False)
io.validate_scalar("F", F, min_value=0, allow_zero=False)
io.validate_scalar("flow_divisor", flow_divisor, min_value=0, allow_zero=False)

meta = {}
if io.to_bool("metadata", _opt("metadata", False)):
    import scriptcontext as sc
    meta = sc.sticky.get("metadata") or {}
    if not meta:
        io.report_issue("metadata is on but sc.sticky['metadata'] is empty.",
                        level="warning", component=COMPONENT)


def get_data(key):
    """Metadata value as compact text (legacy getData)."""
    val = meta.get(key)
    if val is None:
        return "parameter not reported"
    return "".join(ch for ch in str(val) if ch not in "[], ")


# points per curve, and mixing values per point
curve_pts = [curve_points(crv, step, close_loops) for crv in curves]
curve_pts = [pts for pts in curve_pts if pts]

curve_mix = [[None] * len(pts) for pts in curve_pts]
if mode == "mixing":
    mix_values = [io.to_float("mixing_value", v)
                  for v in io.as_list(_opt("mixing_value", None)) if v is not None]
    if not mix_values:
        raise io.ValidationError("mixing mode needs mixing_value (one value, one per curve or one per point).")
    curve_mix = values_per_point(mix_values, [len(p) for p in curve_pts], "mixing_value")
    if any(v < 0 or v > 1 for group in curve_mix for v in group):
        io.report_issue("mixing_value outside 0..1 was clamped.", level="warning", component=COMPONENT)

toolguide = []
if mode == "double":
    pattern = run_length_bools(_opt("stacking", "1"))
    toolguide = [pattern[i % len(pattern)] for i in range(len(curve_pts))]

clean_code = []
if clean_line is not None and clean_freq > 0:
    clean_code = cleaning_lines(cl.divide_crv_equal(clean_line, CLEAN_STEP))

flow = (nozzle * height) / (flow_divisor * math.pi)  # E per mm before the E multiplier
F0 = F_TRAVEL
F1 = F

# ---------------------------------------------------------------------------
# Header
# ---------------------------------------------------------------------------

header = [
    ";Generated with Python / GH",
    ";FLAVOR:" + profile.get("gcode_flavour", "RepRapFirmware"),
    ";TARGET_MACHINE.NAME:" + profile.get("machine_name", "Duet3D Delta"),
    ";NOZZLE.DIAMETER:" + fmt_number(nozzle),
    ";Layer height: " + fmt_number(height),
    ";Mode: " + mode,
    "G21 ;metric values",
    "G90 ;absolute positioning",
    "M82 ;set extruder to absolute mode",
]
if home:
    header.append("G28 ;home all towers")
header.append("T{}".format(start_tool))
if mode == "mixing":
    first_mix = curve_mix[0][0] if curve_pts else 0.0
    header.append(m567_line(mix_tool, mixing_ratios(first_mix, step=mix_step)))
header += [
    "G1 X0 Y0 F1200 ;centre the tool",
    "G92 E0 ;zero the extruded length",
    "G1 F200 E3 ;extrude 3mm of feed stock",
    "G92 E0 ;zero the extruded length again",
    "M207 S5 R2 F1200 Z5 ;set firmware retraction",
]
if meta:
    header.append(";Settings____________")
    header += ["; {} : {}".format(key, get_data(key)) for key in meta]
header += [
    ";Nozzle : " + fmt_number(nozzle),
    ";E : " + fmt_number(E),
    ";F : " + fmt_number(F),
    'M117 "Printing..." ;message on the display',
    ";Start tune",
]
header += tune_lines()
header.append(";Print start")

# ---------------------------------------------------------------------------
# Body
# ---------------------------------------------------------------------------

gcode = []
previewpts = []
mix = []
outside = []

layer_zs = []
for pts in curve_pts:
    z = round(pts[0][2], 6)
    if not layer_zs or z != layer_zs[-1]:
        layer_zs.append(z)
layer_count = len(layer_zs)

ext = 0.0
first = True
lastz = None
layer = -1
tool = start_tool
last_ratios = mixing_ratios(curve_mix[0][0], step=mix_step) if mode == "mixing" and curve_pts else None

for index, pts in enumerate(curve_pts):
    values = curve_mix[index]
    baselayer = index < base_layers

    # tool switching (legacy DeltaGcode_double: T0, T1, base layers on T0, then the pattern)
    if mode == "double":
        if index == 0:
            tool = 0
        elif index == 1:
            tool = 1
        elif baselayer:
            tool = 0
        else:
            gcode.append(gcl.retract())
            tool = 1 if toolguide[index] else 0
        gcode.append("T{}".format(tool))
        if tool == 1:  # print backwards with the extruder on the back
            pts = pts[::-1]
            values = values[::-1]

    if clean_code and index % clean_freq == 0:
        gcode += clean_code

    newlayer = lastz is None or abs(pts[0][2] - lastz) > 1e-6
    if newlayer:
        layer += 1
        gcode.append(";LAYER_COUNT:{}".format(layer_count))
        gcode.append(";LAYER:{}".format(layer))
        gcode.append('M117 "Layer {}/{}"'.format(layer + 1, layer_count))

    yoff = (tool_offset if tool == 0 else -tool_offset) if mode == "double" else 0.0

    for i, pt in enumerate(pts):
        mpt = (pt[0], pt[1] + yoff, pt[2] + z_offset)  # machine coordinates
        if not gcl.is_within_build_volume(profile, *mpt):
            outside.append(mpt)
        previewpts.append(mpt)
        if mode == "mixing":
            mix.append(gl.minmaxcap(0.0, 1.0, values[i]))

        if i == 0:
            if first:
                gcode.append(gcode_move(0, mpt, f=F0))
                first = False
            elif not newlayer and not baselayer:  # same Z: travel fast to the start
                gcode.append(gcode_move(0, mpt, f=F0))
            else:
                gcode.append(gcode_move(1, mpt, f=F1))
            gcode.append(gcl.unretract())
        else:
            ext += E * flow * rs.Distance(pts[i - 1], pt)
            if mode == "mixing":
                ratios = mixing_ratios(values[i], step=mix_step)
                if ratios != last_ratios:
                    gcode.append(m567_line(mix_tool, ratios))
                    last_ratios = ratios
            gcode.append(gcode_move(1, mpt, f=F1, e=ext))
    lastz = pts[-1][2]

gcode.append("G92 E0")
gcode.append(";End GCode")

if outside:
    x, y, z = outside[0]
    io.report_issue(
        "{} points are outside the build volume (r {}, h {}), first at X{:.1f} Y{:.1f} Z{:.1f}.".format(
            len(outside), profile["build_volume"]["r"], profile["build_volume"]["h"], x, y, z),
        level="error", component=COMPONENT)

# ---------------------------------------------------------------------------
# Footer
# ---------------------------------------------------------------------------

footer = [";Play end tune"]
footer += tune_lines()
footer += [
    "G91 ;relative positioning",
    "G1 E-1 F300 ;retract the filament a bit",
    "G1 Z+100 E-10 F1200 ;move Z up a bit and retract filament even more",
    ";M84 ;steppers off",
    "G90 ;absolute positioning",
]

# ---------------------------------------------------------------------------
# Outputs and file
# ---------------------------------------------------------------------------

a = header
c = gcode
d = footer
points = previewpts
preview = rs.AddPolyline(previewpts) if len(previewpts) > 1 else None

filename = name
if meta:
    filename = get_data("code") + "-" + get_data("stacking") + "_" + name

destination = _opt("destination", None)
base_dir = str(destination).rstrip("\\/") if destination else os.path.dirname(os.path.realpath(ghdoc.Path))

if write:
    timestamp = gl.timestamp()
    path = gcl.save_gcode_file(base_dir, filename, header, gcode + footer, timestamp=timestamp)
    print("File Saved " + path + " at " + gl.timestamp(format=3))
else:
    io.report_issue("Set 'write' to True.", level="warning", component=COMPONENT)
