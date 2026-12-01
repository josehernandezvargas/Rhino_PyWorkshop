#! python3
"""KRL program builder: adds a header to KRL code, checks it, previews it, and saves it.

The component takes KRL code and makes a complete program:
  - Header from kukalib (tool, base, start position, PTP speed).
  - A main program that calls each subprogram of the input code, in order.
  - The input code as local subprograms, after the main END.
It then checks the complete program, makes a preview of the LIN and CIRC moves (a line for each
LIN, an arc for each CIRC, two half arcs for CA 360, joined), and can save a .src file with a
timestamp in its name.

The input code is one or more subprograms (DEF ... END blocks), for example the output of the
milling component. Loose lines (no DEF) go into one subprogram with the name sub_name.
The input must not have a header. If it has one, the component stops with an error.

The preview is the programmed path of the tool centre point, in the base of the program.
It does not show approximation (C_DIS), orientation, or acceleration.

COMPONENT INPUTS (change the names and types to the ones you use)
-----------------------------------------------------------------
Name       Type              Access  Unit     Description
krl_code   str               list    -        KRL code: one text with line breaks, a list of lines,
                                              or the path of a .src file.
start_pos  float             list(6) deg      Joint angles A1..A6 of the start position.
tool       int               item    -        Tool number (1 to 16).
base       int               item    -        Base number (1 to 16).
ptp_vel    float             item    percent  Optional. PTP speed. Default 10. (kukalib limits it.)
krl_name   str               item    -        Optional. Program name, cut to 12 characters. The
                                              timestamp is added. Default MILL_TEST.
sub_name   str               item    -        Optional. Name of the subprogram for loose lines.
                                              Default SUB_1.
max_vel    float             item    m/s      Optional. Speed limit for $VEL.CP. Default 0.25.
start_pt   Point3d | Plane   item    mm       Optional. Tool position at the start position
                                              (A1..A6). The preview needs it for the first move.
save       bool              item    -        Optional. True = write the .src file.
folder     str               item    -        Optional. Folder for the file. Default: folder "krl"
                                              next to the .gh file.

COMPONENT OUTPUTS
-----------------
Name  Type          Description
a     list of str   The complete program (header, main program, END, subprograms).
b     list of Curve Preview of LIN and CIRC moves, joined.
c     list of Curve Connectors for PTP moves (not on a straight path), for information.
d     list of str   Report: summary, then one line for each error, warning, or remark.
e     bool          True when the program has no errors.
f     str           Path of the saved file. None when nothing was saved.
"""

__author__ = "joseh"
__version__ = "2026.11.24"

import math
import os
import re
import time

import Rhino.Geometry as rg

import iolib as io
import kukalib as kl

import time

timestamp = time.strftime("%y%m%d")  # adds a timestamp with the date
hourstamp = " at " + time.strftime("%X")  # a timestamp with the hour

comp = ghenv.Component

# Optional inputs: None when not connected
ptp_vel = globals().get("ptp_vel", None) or 10
krl_name = globals().get("krl_name", None) or "MILL_TEST"
sub_name = globals().get("sub_name", None) or "SUB_1"
max_vel = globals().get("max_vel", None) or 0.25
start_pt = globals().get("start_pt", None)
save = globals().get("save", None)
folder = globals().get("folder", None)

# Constants
NAME_PART = 12            # characters of krl_name. With "_yymmdd_HHMM" the name has 24 or less.
STAMP_FORMAT = "%y%m%d_%H%M"
MAX_COORD = 10000.0       # mm. A larger value gives a warning (units?)
MAX_RADIUS = 100000.0     # mm. A larger CIRC radius gives a warning (almost a straight line)
JOIN_TOL = 0.001          # mm, to join the curves
NAME_MAX = 24             # KRL names: 24 characters or less
START_STATUS = "B110"     # Status S of the approach PTP: the robot posture, to avoid singularities
MAX_SHOWN = 10            # most messages of one level that go to the component
NUMBER = r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?"

DEF_RE = re.compile(r"^(?:GLOBAL\s+)?DEF\s+([A-Z_][A-Z0-9_$]*)\s*\(")
END_RE = re.compile(r"^END\s*$")
CALL_RE = re.compile(r"^([A-Z_][A-Z0-9_$]*)\s*\(\s*\)\s*$")
MOTION_RE = re.compile(r"^(LIN_REL|CIRC_REL|PTP_REL|SLIN|SCIRC|SPL|LIN|CIRC|PTP)\b")
VEL_RE = re.compile(r"^\$VEL\.CP\s*=\s*(.+)$")
VEL_AGG_RE = re.compile(r"^\$VEL\s*=\s*\{.*?\bCP\s+(" + NUMBER + ")")
CDIS_RE = re.compile(r"^\$APO\.CDIS\s*=\s*(.+)$")
BAS_RE = re.compile(r"^BAS\s*\(\s*#(VEL_PTP|ACC_PTP)\s*,\s*(" + NUMBER + ")")
VALUE_RE = re.compile(r"\b([A-Z]\d?)\s+(" + NUMBER + ")")
CA_RE = re.compile(r"\bCA\s+(" + NUMBER + ")")
APPROX_RE = re.compile(r"\bC_(DIS|VEL|ORI|PTP)\b")


# ---------------------------------------------------------------------------
# Vector helpers (plain tuples, mm)
# ---------------------------------------------------------------------------

def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])

def _mul(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)

def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])

def _dist(a, b):
    d = _sub(a, b)
    return math.sqrt(_dot(d, d))


# ---------------------------------------------------------------------------
# Geometry of the moves
# ---------------------------------------------------------------------------

def circle_through(p1, p2, p3):
    """Centre, unit normal and radius of the circle through three points.

    The normal is chosen so that p1, p2, p3 go counter-clockwise about it.

    Raises:
        iolib.ValidationError: the three points are on one line.
    """
    a = _sub(p2, p1)
    b = _sub(p3, p1)
    n = _cross(a, b)
    n2 = _dot(n, n)
    if n2 < 1e-12:
        raise io.ValidationError("The three points of the arc are on one line.")
    offset = _mul(_cross(_sub(_mul(b, _dot(a, a)), _mul(a, _dot(b, b))), n), 1.0 / (2.0 * n2))
    centre = _add(p1, offset)
    radius = math.sqrt(_dot(offset, offset))
    length = math.sqrt(n2)
    return centre, _mul(n, 1.0 / length), radius


def rotate_about(point, centre, normal, degrees):
    """Point turned by `degrees` about the axis through `centre` along `normal` (right-hand rule)."""
    t = math.radians(degrees)
    v = _sub(point, centre)
    rotated = _add(_add(_mul(v, math.cos(t)), _mul(_cross(normal, v), math.sin(t))),
                   _mul(normal, _dot(normal, v) * (1.0 - math.cos(t))))
    return _add(centre, rotated)


def circ_segment(start, aux, end, ca):
    """Segment, new position, length and radius of one CIRC move.

    Args:
        start, aux, end (tuple[float, float, float]): start point, auxiliary point, end point, mm.
        ca (float | None): circular angle in degrees (sign = direction), or None.

    Returns:
        tuple: (segment, new_position, length_mm, radius_mm). The segment is
        ("ARC", p0, pm, p1), ("CIRCLE", p0, aux, end) or None (CA above 360).

    Raises:
        iolib.ValidationError: the points are on one line, or CA is 0.
    """
    centre, normal, radius = circle_through(start, aux, end)
    if ca is None:
        v0, v1 = _sub(start, centre), _sub(end, centre)
        angle = math.atan2(_dot(_cross(v0, v1), normal), _dot(v0, v1)) % (2.0 * math.pi)
        return ("ARC", start, aux, end), end, radius * angle, radius
    if abs(ca) < 1e-9:
        raise io.ValidationError("CA is 0.")
    length = radius * math.radians(abs(ca))
    if abs(abs(ca) - 360.0) < 1e-9:
        return ("CIRCLE", start, aux, end), start, length, radius      # the robot is at the start again
    arc_end = rotate_about(start, centre, normal, ca)
    if abs(ca) < 360.0:
        return ("ARC", start, rotate_about(start, centre, normal, ca / 2.0), arc_end), arc_end, length, radius
    return None, arc_end, length, radius


# ---------------------------------------------------------------------------
# Reading the code
# ---------------------------------------------------------------------------

def lines_from_input(code):
    """Flat list of lines from a text, a list of texts, or the path of a .src file.

    Args:
        code (str | list[str]): KRL code.

    Returns:
        list[str]: lines.

    Raises:
        iolib.ValidationError: no code.
    """
    items = code if isinstance(code, (list, tuple)) else [code]
    items = [str(item) for item in items if item is not None]
    if len(items) == 1 and "\n" not in items[0] and os.path.isfile(items[0].strip()):
        path = items[0].strip()
        for encoding in ("utf-8", "cp1252"):
            try:
                with open(path, "r", encoding=encoding) as handle:
                    items = [handle.read()]
                break
            except UnicodeDecodeError:
                continue
    lines = []
    for item in items:
        lines.extend(item.splitlines())
    if not any(line.strip() for line in lines):
        raise io.ValidationError("krl_code is empty.")
    return lines


def values_of(block):
    """Dictionary of values from the text inside the braces of a KRL aggregate: {"X": 1.0, ...}."""
    result = {}
    for key, number in VALUE_RE.findall(block):
        if key not in result:
            result[key] = float(number)
    return result


def resolve_xyz(values, current):
    """X, Y, Z from an aggregate. A missing component comes from the current position.

    Returns:
        tuple | None: (X, Y, Z), or None when a component is missing and the position is unknown.
    """
    out = []
    for i, key in enumerate("XYZ"):
        if key in values:
            out.append(values[key])
        elif current is not None:
            out.append(current[i])
        else:
            return None
    return tuple(out)


def check_velocity(value, line_no, limit, messages):
    """Check a $VEL.CP value in m/s. Adds an error, and a warning about units when it is above the limit.

    Returns:
        float | None: the speed, or None when it is not valid.
    """
    if value <= 0:
        messages.append(("error", line_no, "$VEL.CP = {} m/s. The speed must be above 0.".format(value)))
        return None
    if value > limit:
        messages.append(("error", line_no, "$VEL.CP = {} m/s. The limit is {} m/s.".format(value, limit)))
        messages.append(("warning", line_no, "Speeds are in m/s. {} is very high. Did you enter mm/s?".format(value)))
        return None
    return value


def first_def_name(lines, names):
    """Name of the first DEF in the code (the main program of a complete program)."""
    for raw in lines:
        match = DEF_RE.match(raw.split(";")[0].strip().upper())
        if match:
            return match.group(1)
    return None


def analyze(lines, limit, start_xyz):
    """Check the KRL lines and find the motion segments.

    Args:
        lines (list[str]): KRL lines.
        limit (float): speed limit for $VEL.CP, m/s.
        start_xyz (tuple | None): tool position at the start position (the PTP with axis values), mm.

    Returns:
        tuple: (messages, segments, ptp_segments, stats).
        messages: list of (level, line_number, text). Level is "error", "warning" or "remark".
        segments: ("LIN", p0, p1), ("ARC", p0, pm, p1) or ("CIRCLE", p0, aux, end).
        ptp_segments: list of (p0, p1).
        stats: dictionary with counts, path length (mm), estimated time (s) and speeds (m/s).
    """
    messages = []
    segments = []
    ptp_segments = []
    stats = {"lin": 0, "circ": 0, "ptp": 0, "length": 0.0, "time": 0.0, "speeds": []}

    has_def = any(DEF_RE.match(l.split(";")[0].strip().upper()) for l in lines)
    has_ini = any(l.strip().upper().startswith(("&ACCESS", ";FOLD INI")) or l.strip().upper() == "INI"
                  for l in lines)       # True for a complete program with a header

    stack = []              # open DEF: (name, line)
    names = set()
    folds = []              # open FOLD: line numbers
    calls = []              # (name, line)
    pos = start_xyz
    vel = None
    cdis = None
    tool_set = False
    base_set = False
    seen = set()            # messages that go out only once
    zero_length = 0
    after_ptp = False       # True until the first LIN or CIRC after a PTP

    for n, raw in enumerate(lines, 1):
        stripped = raw.strip()
        upper = stripped.upper()
        if upper.startswith(";FOLD"):
            folds.append(n)
            continue
        if upper.startswith(";ENDFOLD"):
            if folds:
                folds.pop()
            else:
                messages.append(("error", n, ";ENDFOLD without ;FOLD."))
            continue
        text = upper.split(";")[0].strip()
        if not text or text.startswith("&"):
            continue
        if re.search(r"\b(NAN|INF)\b", text):
            messages.append(("error", n, "The line has NaN or INF."))

        # Structure
        match = DEF_RE.match(text)
        if match:
            name = match.group(1)
            if stack:
                messages.append(("error", n, "DEF {} inside DEF {} (line {}). Close it with END.".format(
                    name, stack[-1][0], stack[-1][1])))
            if len(name) > NAME_MAX:
                messages.append(("error", n, "Name {} has more than {} characters.".format(name, NAME_MAX)))
            if name in names:
                messages.append(("error", n, "Name {} is defined two times.".format(name)))
            names.add(name)
            stack.append((name, n))
            continue
        if END_RE.match(text):
            if stack:
                stack.pop()
            else:
                messages.append(("error", n, "END without DEF."))
            continue
        match = CALL_RE.match(text)
        if match:
            calls.append((match.group(1), n))
            continue

        # Settings
        match = VEL_RE.match(text) or VEL_AGG_RE.match(text)
        if match:
            try:
                vel = check_velocity(float(match.group(1)), n, limit, messages)
            except ValueError:
                messages.append(("error", n, "$VEL.CP value is not a number: {}".format(match.group(1))))
                vel = None
            if vel is not None:
                stats["speeds"].append(vel)
            continue
        match = CDIS_RE.match(text)
        if match:
            try:
                cdis = float(match.group(1))
                if cdis < 0:
                    messages.append(("error", n, "$APO.CDIS is negative."))
            except ValueError:
                messages.append(("error", n, "$APO.CDIS value is not a number: {}".format(match.group(1))))
            continue
        match = BAS_RE.match(text)
        if match:
            if not 1.0 <= float(match.group(2)) <= 100.0:
                messages.append(("error", n, "{} must be from 1 to 100 percent.".format(match.group(1))))
            continue
        if re.match(r"^\$TOOL\s*=", text) or re.search(r"^FDAT_ACT\s*=.*\bTOOL_NO\b", text):
            tool_set = True
        if re.match(r"^\$BASE\s*=", text) or re.search(r"^FDAT_ACT\s*=.*\bBASE_NO\b", text):
            base_set = True
        if re.match(r"^(\$TOOL|\$BASE|FDAT_ACT)\s*=", text):
            continue

        # Motions
        match = MOTION_RE.match(text)
        if not match:
            continue
        kind = match.group(1)
        if has_def and not stack:
            messages.append(("error", n, "{} is outside of a DEF ... END block.".format(kind)))
        if text.count("{") != text.count("}"):
            messages.append(("error", n, "{} has braces that do not match.".format(kind)))
            continue
        blocks = re.findall(r"\{([^}]*)\}", text)
        tail = text[text.rfind("}") + 1:] if blocks else text
        if not blocks:
            messages.append(("error", n, "{} has no position.".format(kind)))
            continue
        if kind == "SPL":
            if "spl" not in seen:
                seen.add("spl")
                messages.append(("remark", n, "SPL is shown as a straight line in the preview."))
            kind = "LIN"
        elif kind == "SLIN":
            kind = "LIN"
        elif kind == "SCIRC":
            kind = "CIRC"

        if kind != "PTP" and kind != "PTP_REL":
            if vel is None and "novel" not in seen:
                seen.add("novel")
                messages.append(("warning" if has_ini else "remark", n,
                                 "The first {} has no $VEL.CP before it. {}".format(
                                     kind, "Set the speed in the program." if has_ini
                                     else "The calling program must set it.")))
            if has_ini and not (tool_set and base_set) and "notool" not in seen:
                seen.add("notool")
                messages.append(("warning", n, "$TOOL or $BASE is not set before the first {}.".format(kind)))
            approx = APPROX_RE.search(tail)
            if approx and approx.group(1) == "DIS" and "cdis" not in seen:
                if cdis is None:
                    seen.add("cdis")
                    messages.append(("warning", n, "C_DIS is used before $APO.CDIS is set."))
                elif cdis == 0:
                    seen.add("cdis")
                    messages.append(("warning", n, "C_DIS is used with $APO.CDIS = 0."))

        values = [values_of(b) for b in blocks]
        points = []
        for v in values:
            points.append(resolve_xyz(v, pos))
        if any(abs(c) > MAX_COORD for p in points if p for c in p) and "coord" not in seen:
            seen.add("coord")
            messages.append(("warning", n, "A coordinate is above {:.0f} mm. Are the units mm?".format(MAX_COORD)))

        if kind == "PTP":
            stats["ptp"] += 1
            end = points[0]
            if "X" not in values[0] and "Y" not in values[0] and "Z" not in values[0]:
                end = start_xyz         # tool position at the start position (input start_pt)
                if end is None and "ptp_axes" not in seen:
                    seen.add("ptp_axes")
                    messages.append(("remark", n, "PTP with axis values: the tool position is not known. "
                                                  "Use the input start_pt to show the first move."))
            if pos is not None and end is not None:
                ptp_segments.append((pos, end))
            pos = end
            after_ptp = True
            continue
        if kind == "PTP_REL":
            stats["ptp"] += 1
            pos = None
            if "ptp_rel" not in seen:
                seen.add("ptp_rel")
                messages.append(("remark", n, "PTP_REL moves the axes: the position is not known after it."))
            continue

        if kind == "LIN" or kind == "LIN_REL":
            stats["lin"] += 1
            if kind == "LIN_REL":
                if pos is None:
                    messages.append(("error", n, "LIN_REL needs a known start position."))
                    continue
                end = _add(pos, tuple(values[0].get(k, 0.0) for k in "XYZ"))
            else:
                end = points[0]
                if end is None:
                    messages.append(("error", n, "LIN has no X, Y, Z and the start position is not known."))
                    continue
            if pos is None:
                if "nostart" not in seen:
                    seen.add("nostart")
                    messages.append(("remark", n, "The first move has no known start. It has no segment. "
                                                  "Use the input start_pt to show it."))
            else:
                length = _dist(pos, end)
                if length < 1e-6:
                    if not after_ptp:           # the approach PTP ends where the first LIN ends
                        zero_length += 1
                else:
                    segments.append(("LIN", pos, end))
                    stats["length"] += length
                    if vel:
                        stats["time"] += length / 1000.0 / vel
            pos = end
            after_ptp = False
            continue

        # CIRC and CIRC_REL
        after_ptp = False
        stats["circ"] += 1
        if len(blocks) < 2:
            messages.append(("error", n, "{} needs an auxiliary point and an end point.".format(kind)))
            continue
        if pos is None:
            messages.append(("error", n, "{} needs a known start position.".format(kind)))
            pos = points[1]
            continue
        if kind == "CIRC_REL":
            aux = _add(pos, tuple(values[0].get(k, 0.0) for k in "XYZ"))
            end = _add(pos, tuple(values[1].get(k, 0.0) for k in "XYZ"))
        else:
            aux, end = points[0], points[1]
            if aux is None or end is None:
                messages.append(("error", n, "CIRC has no complete X, Y, Z."))
                continue
        found = CA_RE.search(tail)
        ca = float(found.group(1)) if found else None
        try:
            segment, new_pos, length, radius = circ_segment(pos, aux, end, ca)
        except io.ValidationError as error:
            messages.append(("error", n, "{}: {}".format(kind, error)))
            pos = end
            continue
        if radius > MAX_RADIUS:
            messages.append(("warning", n, "CIRC radius is {:.0f} mm. The three points are almost on one line.".format(radius)))
        if ca is not None and abs(ca) > 360.0:
            messages.append(("warning", n, "CA {} is above 360. The preview does not show it.".format(ca)))
        if segment is not None:
            segments.append(segment)
        stats["length"] += length
        if vel:
            stats["time"] += length / 1000.0 / vel
        pos = new_pos

    # Checks at the end of the code
    for name, line_no in stack:
        messages.append(("error", line_no, "DEF {} has no END.".format(name)))
    for line_no in folds:
        messages.append(("warning", line_no, ";FOLD has no ;ENDFOLD."))
    for name, line_no in calls:
        if name not in names:
            messages.append(("warning" if has_ini else "remark", line_no,
                             "{} ( ) is called but not defined in this code.".format(name)))
    if has_ini:
        called = set(name for name, _ in calls)
        for name in sorted(names):
            if name not in called and name != first_def_name(lines, names):
                messages.append(("remark", None, "Subprogram {} is defined but not called.".format(name)))
    if zero_length:
        messages.append(("warning", None, "{} LIN move(s) have zero length.".format(zero_length)))
    if not segments and stats["lin"] + stats["circ"] == 0:
        messages.append(("warning", None, "The code has no LIN or CIRC moves."))
    return messages, segments, ptp_segments, stats


# ---------------------------------------------------------------------------
# Preview
# ---------------------------------------------------------------------------

def preview_curves(segments):
    """Rhino curves from the segments, joined. Lines for LIN, arcs for CIRC.

    A full circle (CIRC with CA 360) is made of two half arcs, so that it joins to the path.
    """
    curves = []
    for seg in segments:
        p = [rg.Point3d(q[0], q[1], q[2]) for q in seg[1:]]
        if seg[0] == "LIN":
            curves.append(rg.LineCurve(p[0], p[1]))
        elif seg[0] == "ARC":
            curves.append(rg.ArcCurve(rg.Arc(p[0], p[1], p[2])))
        else:
            centre, _, _ = circle_through(seg[1], seg[2], seg[3])
            opposite = _sub(_mul(centre, 2.0), seg[1])
            mirror = _sub(_mul(centre, 2.0), seg[2])
            curves.append(rg.ArcCurve(rg.Arc(p[0], p[1], rg.Point3d(*opposite))))
            curves.append(rg.ArcCurve(rg.Arc(rg.Point3d(*opposite), rg.Point3d(*mirror), p[0])))
    return list(rg.Curve.JoinCurves(curves, JOIN_TOL)) if curves else []


def connector_curves(ptp_segments):
    """Straight lines between the start and end of each PTP move (information only)."""
    return [rg.LineCurve(rg.Point3d(*a), rg.Point3d(*b)) for a, b in ptp_segments]


def start_from_input(value):
    """(X, Y, Z) from a Point3d, a Plane, or three numbers. None when not connected."""
    if value is None:
        return None
    if hasattr(value, "Origin"):
        value = value.Origin
    if hasattr(value, "X"):
        return (float(value.X), float(value.Y), float(value.Z))
    if isinstance(value, (list, tuple)) and len(value) >= 3:
        return (float(value[0]), float(value[1]), float(value[2]))
    raise io.ValidationError("start_pt must be a point, a plane, or three numbers.")


def report_lines(messages, stats):
    """Report as text lines: summary first, then errors, warnings and remarks."""
    out = []
    speeds = stats["speeds"]
    out.append("LIN {}, CIRC {}, PTP {}".format(stats["lin"], stats["circ"], stats["ptp"]))
    out.append("Path length (LIN and CIRC): {:.1f} mm".format(stats["length"]))
    if speeds:
        out.append("Speeds $VEL.CP: {} to {} m/s".format(min(speeds), max(speeds)))
        out.append("Estimated time at the set speeds: {:.1f} s (no acceleration)".format(stats["time"]))
    order = {"error": 0, "warning": 1, "remark": 2}
    for level, line_no, text in sorted(messages, key=lambda m: (order[m[0]], m[1] or 0)):
        where = "line {}".format(line_no) if line_no else "code"
        out.append("{}: {}: {}".format(level.upper(), where, text))
    return out


# ---------------------------------------------------------------------------
# Program builder
# ---------------------------------------------------------------------------

def split_blocks(lines, default_name):
    """Subprograms (DEF ... END blocks) of the input code.

    Args:
        lines (list[str]): KRL lines of the input code.
        default_name (str): subprogram name when the code has no DEF (loose lines).

    Returns:
        list[tuple[str, list[str]]]: (name, lines) for each subprogram.

    Raises:
        iolib.ValidationError: the code has a header, code outside DEF ... END, a DEF inside a
            DEF, or a DEF without END.
    """
    upper = [l.split(";")[0].strip().upper() for l in lines]
    if any(l.strip().upper().startswith(("&ACCESS", ";FOLD INI")) or u == "INI"
           for l, u in zip(lines, upper)):
        raise io.ValidationError("The code has a header already. Use only subprograms (DEF ... END) "
                                 "or loose lines of motions.")
    if not any(DEF_RE.match(u) for u in upper):
        body = [l.rstrip() for l in lines]
        return [(default_name, ["DEF {} ( )".format(default_name)] + body + ["END"])]
    blocks = []
    name = None
    current = None
    for n, (raw, text) in enumerate(zip(lines, upper), 1):
        if current is None:
            match = DEF_RE.match(text)
            if match:
                name = re.search(r"DEF\s+(\w+)", raw, re.I).group(1)
                current = [raw.rstrip()]
            elif text:
                raise io.ValidationError("Line {}: code outside of DEF ... END.".format(n))
        else:
            if DEF_RE.match(text):
                raise io.ValidationError("Line {}: DEF inside DEF {}.".format(n, name))
            current.append(raw.rstrip())
            if END_RE.match(text):
                blocks.append((name, current))
                current = None
    if current is not None:
        raise io.ValidationError("DEF {} has no END.".format(name))
    return blocks


def approach_ptp(blocks, status):
    """PTP line to the position of the first LIN of the subprograms, with Status S.

    S sets the robot posture. The linear moves that follow keep this posture.

    Args:
        blocks (list[tuple[str, list[str]]]): subprograms from split_blocks(), in call order.
        status (str): Status S as binary digits, for example "B110".

    Returns:
        str: the KRL line.

    Raises:
        iolib.ValidationError: there is no LIN, or the first one has no complete X, Y, Z, A, B, C.
    """
    for _, block in blocks:
        for raw in block:
            text = raw.split(";")[0].strip().upper()
            if not re.match(r"^S?LIN\b", text):
                continue
            found = re.search(r"\{([^}]*)\}", text)
            values = values_of(found.group(1)) if found else {}
            if not all(key in values for key in "XYZABC"):
                raise io.ValidationError("The first LIN needs X, Y, Z, A, B, C for the approach PTP.")
            pose = ",".join("{} {}".format(key, values[key]) for key in "XYZABC")
            return "PTP {{{},S '{}'}}".format(pose, status)
    raise io.ValidationError("The code has no LIN move for the approach PTP.")


def build_program(krl_obj, blocks, start_pos, tool, base, ptp_vel, end_pos=None):
    """Complete program: header, approach PTP, calls to the subprograms, END, and the subprograms.

    Args:
        krl_obj (kukalib.KukaKRL): new program object.
        blocks (list[tuple[str, list[str]]]): subprograms from split_blocks().
        start_pos (list[float]): joint angles A1..A6, degrees.
        end_pos (list[float]): joint angles A1..A6, degrees.
        tool (int): tool number (1 to 16).
        base (int): base number (1 to 16).
        ptp_vel (float): PTP speed, percent.

    Returns:
        list[str]: lines of the complete program.

    Raises:
        iolib.ValidationError: a name is not valid, is used two times, or is the program name.
    """

    end_pos = start_pos if end_pos is None else end_pos
    seen = set([krl_obj.name.upper()])
    for name, _ in blocks:
        if kl.krl_name(name) != name:
            raise io.ValidationError("Subprogram name {} is not a valid KRL name.".format(name))
        if name.upper() in seen:
            raise io.ValidationError("Name {} is used two times, or it is the program name.".format(name))
        seen.add(name.upper())
    krl_obj.set_tool(tool)
    krl_obj.set_base(base)
    krl_obj.krl_header(start_pos, ptp_vel)
    krl_obj.add_line(approach_ptp(blocks, START_STATUS))
    for name, _ in blocks:
        krl_obj.add_line("{} ( )".format(name))
    for _, block in blocks:
        krl_obj.subprograms.append(list(block))
    krl_obj.ptp(end_pos) # adds a end position
    return krl_obj.full_program()


# ---------------------------------------------------------------------------
# Component
# ---------------------------------------------------------------------------

io.validate_scalar("max_vel", max_vel, min_value=0, allow_zero=False)
if start_pos is None or len(start_pos) != 6:
    raise io.ValidationError("start_pos needs 6 joint angles A1..A6.")

stamp = time.strftime(STAMP_FORMAT)
program_name = "{}_{}".format(kl.krl_name(krl_name)[:NAME_PART], stamp)
krl = kl.KukaKRL(program_name)

input_blocks = split_blocks(lines_from_input(krl_code), kl.krl_name(sub_name))
program = build_program(krl, input_blocks, [float(v) for v in start_pos], tool, base, ptp_vel)

found_messages, found_segments, found_ptp, found_stats = analyze(
    program, float(max_vel), start_from_input(start_pt))

for found_level in ("error", "warning"):
    selected = [m for m in found_messages if m[0] == found_level]
    for found_message in selected[:MAX_SHOWN]:
        io.report_issue("line {}: {}".format(found_message[1] or "-", found_message[2]),
                        level=found_level, component=comp)
    if len(selected) > MAX_SHOWN:
        io.report_issue("{} more {}(s). See output d.".format(len(selected) - MAX_SHOWN, found_level),
                        level=found_level, component=comp)

has_errors = any(m[0] == "error" for m in found_messages)

# Save routine: kukalib writes the file. The name has the timestamp, so no file is overwritten
# by a later run (unless it is in the same minute).
saved_path = None
if save is True:
    if has_errors:
        io.report_issue("The file is not saved: the program has errors. See output d.",
                        level="error", component=comp)
    else:
        if folder:
            krl_dir = str(folder)
        else:
            doc_path = ghdoc.Path
            if not doc_path:
                raise io.ValidationError("Save the Grasshopper file first, or use the input folder.")
            krl_dir = os.path.join(os.path.dirname(os.path.realpath(doc_path)), "krl")
        if not os.path.isdir(krl_dir):
            os.makedirs(krl_dir)
        saved_path = krl.write_file(os.path.join(krl_dir, krl.name + ".src"))
        io.report_issue("File saved: " + saved_path, level="remark", component=comp)
        # print the filepath and a timestamp with the hour
        print( 'KRL name: ' + krl.name)
        print('File Saved  ' + saved_path + hourstamp)
else:
    io.report_issue("Set 'save' to True to write the file.", level="remark", component=comp)

a = program
b = preview_curves(found_segments)
c = connector_curves(found_ptp)
d = report_lines(found_messages, found_stats)
e = not has_errors
f = saved_path