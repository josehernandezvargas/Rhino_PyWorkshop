
#! python3
#r: 

"""
Short summary of what the function does.

Args:
	param1 (Type): What it is, expected units or structure.
	param2 (Type): What it is.

Returns:
	ReturnType: What the function returns and in what format.
"""

__author__ = "joseh"
__version__ = "2024.08.14"


from asyncio import proactor_events
from ctypes import pointer

import System
import Rhino
import Grasshopper as gh
import os
import rhinoscriptsyntax as rs
import Rhino.Geometry as rg
from ghpythonlib import treehelpers as th
import geometrylib as gl
import kukalib as kl
import iolib as io
import math
import time

comp = ghenv.Component


# ---------------------------------------------------------------------------
# Vector helpers (plain tuples, mm) FIXME: move to geometry lib and check dependencies
# ---------------------------------------------------------------------------

def _xyz(v):
    return (float(v.X), float(v.Y), float(v.Z))

def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])

def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

def _mul(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)

def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])

def _unit(a):
    length = math.sqrt(_dot(a, a))
    if length < 1e-9:
        raise io.ValidationError("A plane axis has zero length.")
    return _mul(a, 1.0 / length)

def _point_on_circle(center, x_axis, y_axis, z_axis, radius, theta, height):
    """Point at angle theta (radians, from the X axis) on a circle, moved along Z by height."""
    c, s = math.cos(theta), math.sin(theta)
    return tuple(center[i] + (x_axis[i] * c + y_axis[i] * s) * radius + z_axis[i] * height
                 for i in range(3))

# ________________________________________________________


# def add_helix(center_pt, normal, radius, turns, height, samples = 6, dir = -1):
#     """Adds a helix  """
#     plane = rs.PlaneFromNormal(center_pt, normal)
#     x_vector = plane[1]
#     first_pt = rs.CopyObject(center_pt, x_vector * radius)
#     output = []
#     for i in range(samples * turns):
#         z = height / (samples * turns)
#         angle = 360 / samples
#         output.append(rs.RotateObject(first_pt, center_pt, angle, normal, copy=True))
#     return output

# def add_spiral(center_pt, normal, radius_start, radius_end, turns, height=0.0,
#                samples=6, direction=-1, x_axis=None):
#     """Points of a spiral or a helix around an axis. The start point is included.

#     The radius changes in a straight line from radius_start to radius_end.
#     The height changes in a straight line from 0 to height.

#     Args:
#         center_pt (Point3d): centre of the first turn, mm.
#         normal (Vector3d): axis direction. Positive height goes along it.
#         radius_start (float): radius at the first point, mm (> 0).
#         radius_end (float): radius at the last point, mm (> 0).
#         turns (float): number of turns (> 0). It can be a fraction.
#         height (float): movement along the normal from the first to the last
#             point, mm. 0 = flat spiral. Negative = against the normal.
#         samples (int): points for each turn (>= 3). Default 6.
#         direction (int): +1 = counter-clockwise, -1 = clockwise, seen against the normal.
#         x_axis (Vector3d | None): direction of the first point from the centre.
#             None = the X axis that Rhino makes for the normal.

#     Returns:
#         list[Point3d]: samples * turns + 1 points.
#     """
#     center = rs.coerce3dpoint(center_pt)
#     if not center:
#         raise io.ValidationError("center_pt is not a valid point.")
#     radius_start = io.validate_scalar("radius_start", radius_start, min_value=0, allow_zero=False)
#     radius_end = io.validate_scalar("radius_end", radius_end, min_value=0, allow_zero=False)
#     turns = io.validate_scalar("turns", turns, min_value=0, allow_zero=False)
#     height = io.validate_scalar("height", height)
#     samples = int(io.validate_scalar("samples", samples, min_value=3))
#     if direction not in (-1, 1):
#         raise io.ValidationError("direction must be 1 (counter-clockwise) or -1 (clockwise).")

#     plane = rs.PlaneFromNormal(center, normal, x_axis)
#     if not plane:
#         raise io.ValidationError("normal is not a valid vector.")
#     x, y, n = plane.XAxis, plane.YAxis, plane.ZAxis

#     count = max(1, int(round(samples * turns)))
#     points = []
#     for i in range(count + 1):
#         t = float(i) / count                         # 0 to 1 along the curve
#         angle = direction * 2.0 * math.pi * turns * t
#         radius = radius_start + (radius_end - radius_start) * t
#         dz = height * t
#         points.append(rg.Point3d(
#             center.X + (x.X * math.cos(angle) + y.X * math.sin(angle)) * radius + n.X * dz,
#             center.Y + (x.Y * math.cos(angle) + y.Y * math.sin(angle)) * radius + n.Y * dz,
#             center.Z + (x.Z * math.cos(angle) + y.Z * math.sin(angle)) * radius + n.Z * dz))
#     return points

#_______________________________________________________________________________________
# ARC Functions

def full_circle(center, x_axis, y_axis, z_axis, radius, direction, start_sign=1):
    """One CIRC with CA 360 for a full circle.

    Args:
        center (tuple[float, float, float]): circle centre, mm.
        x_axis, y_axis, z_axis (tuple[float, float, float]): unit vectors of the plane.
        radius (float): circle radius, mm.
        direction (int): +1 counter-clockwise, -1 clockwise.
        start_sign (int): +1 = the robot is at center + x_axis * radius.
            -1 = the robot is at center - x_axis * radius.

    Returns:
        tuple: (aux, end, 360). aux is at 90 degrees and end at 180 degrees from
        the start point. The robot ends at the start point.
    """
    start_angle = 0.0 if start_sign == 1 else math.pi
    aux = _point_on_circle(center, x_axis, y_axis, z_axis, radius,
                           start_angle + direction * math.pi / 2.0, 0.0)
    end = _point_on_circle(center, x_axis, y_axis, z_axis, radius,
                           start_angle + direction * math.pi, 0.0)
    return (aux, end, 360.0)


def spiral_arcs(center, x_axis, y_axis, z_axis, radius_end, n_turns, direction):
    """Spiral from the centre to radius_end, made of half circles (CIRC, no CA).

    Each half circle starts where the last one ends, on the X axis, with the same
    tangent direction. The radius grows by radius_end / n_turns for each turn.
    The spiral ends at center + x_axis * radius_end.

    Args:
        center (tuple[float, float, float]): start of the spiral, mm.
        x_axis, y_axis, z_axis (tuple[float, float, float]): unit vectors of the plane.
        radius_end (float): radius at the end, mm (> 0).
        n_turns (int): number of turns (>= 1). The number of arcs is 2 * n_turns.
        direction (int): +1 counter-clockwise, -1 clockwise.

    Returns:
        list[tuple]: (aux, end, None) tuples.
    """
    pitch = radius_end / n_turns
    arcs = []
    previous = center
    for k in range(1, 2 * n_turns + 1):
        end = _add(center, _mul(x_axis, ((-1) ** k) * k * pitch / 2.0))
        mid = _mul(_add(previous, end), 0.5)
        radius = pitch * (2 * k - 1) / 4.0
        side = direction * ((-1) ** (k + 1))
        aux = _add(mid, _mul(y_axis, side * radius))
        arcs.append((aux, end, None))
        previous = end
    return arcs


def entry_arc(center, x_axis, y_axis, radius_from, radius_to, direction):
    """Half circle from center + x_axis * radius_from to center - x_axis * radius_to.

    The radius changes from radius_from to radius_to along the arc (clearance 0 at the
    end). The next arc must start at center - x_axis * radius_to (start_sign=-1).

    Returns:
        tuple: (aux, end, None).
    """
    mid = _add(center, _mul(x_axis, (radius_from - radius_to) / 2.0))
    radius = (radius_from + radius_to) / 2.0
    aux = _add(mid, _mul(y_axis, direction * radius))
    end = _add(center, _mul(x_axis, -radius_to))
    return (aux, end, None)


def helix_arcs(center, x_axis, y_axis, z_axis, radius, direction, n_turns, height, start_sign=-1):
    """Helix as one CIRC for each half turn. The three points of each arc are on the true helix.

    A CIRC arc is flat, so each half turn is a circle in a slightly tilted plane. Its radius is
    larger than `radius` by about (height / (2 * n_turns)) ** 2 / (8 * radius).

    Args:
        center (tuple[float, float, float]): centre at the start height, mm.
        x_axis, y_axis, z_axis (tuple[float, float, float]): unit vectors of the plane.
        radius (float): helix radius, mm.
        direction (int): +1 counter-clockwise, -1 clockwise.
        n_turns (int): number of turns (>= 1).
        height (float): movement along Z from start to end, mm. Negative = down.
        start_sign (int): +1 = start at center + x_axis * radius, -1 = at center - x_axis * radius.

    Returns:
        list[tuple]: 2 * n_turns tuples (aux, end, None).
    """
    start_angle = 0.0 if start_sign == 1 else math.pi
    half_turns = 2 * n_turns
    arcs = []
    for k in range(1, half_turns + 1):
        aux = _point_on_circle(center, x_axis, y_axis, z_axis, radius,
                               start_angle + direction * math.pi * (k - 0.5),
                               height * (k - 0.5) / half_turns)
        end = _point_on_circle(center, x_axis, y_axis, z_axis, radius,
                               start_angle + direction * math.pi * k,
                               height * k / half_turns)
        arcs.append((aux, end, None))
    return arcs

# _________________________________________________________________________________

# inputs

sub_name = globals().get("sub_name", None) or "MILL_HOLES"
krl_name = globals().get("krl_name", None) or "MILL_TEST"
# start_pos = globals().get("start_pos", None)

# Parameters - validate inputs using iolib

MAX_VEL = 0.25 # speed in m/s
MAX_PTP = 10 # speed in percentage
ROUGH_DIR = -1            # -1 = clockwise, +1 = counter-clockwise, seen against the plane Z axis.
                          # Roughing = conventional milling. Finishing = opposite (climbing).

TOOL = 3
BASE = 2

diameter = io.validate_scalar("diameter", diameter, allow_zero=False)
depth = io.validate_scalar("depth", depth, allow_zero=False)
target_stepdown = io.validate_scalar("target_stepdown", target_stepdown, allow_zero=False)
z_start = io.validate_scalar("z_start", z_start, min_value=0)
z_travel = io.validate_scalar("z_travel", z_travel, min_value=0)
if z_travel < z_start:
    raise io.ValidationError("z_travel must be >= z_start.")


# Constants
MAX_VEL = 0.25            # m/s
ROUGH_DIR = -1            # -1 = clockwise, +1 = counter-clockwise, seen against the plane Z axis.
                          # Roughing = conventional milling. Finishing = opposite (climbing).
                          # Check both directions for the spindle rotation of your tool.
FLIP_TOOL = False         # True = turn the tool 180 degrees about its X axis (see kukalib.pose)
DWELL_S = 1.0             # dwell after the first contact, seconds
APPROX_DIS = 0.2          # $APO.CDIS in mm, used between chained arcs
FINISH_DIR = 1            # finishing direction: counter-clockwise = climb milling (spindle M3)
FINISH_TURNS = 2          # full circles at each finishing level
FINISH_STEPDOWN = 1.0     # finishing step down, fraction of tool_diameter
XYZ_DECIMALS = 3          # decimals of X, Y, Z in the program (kukalib default is 1)


# Control speeds

def check_speed(value, label="vel", component=None):
    """Check a speed in m/s. Warn about wrong units, then raise an error above the cap.

    Args:
        value (float): speed, m/s.
        label (str): input name, for the messages.
        component (Grasshopper component | None): shows the warning on the component.

    Returns:
        float: the speed, m/s.
    """
    value = io.validate_scalar(label, value, min_value=0, allow_zero=False)
    if value > MAX_VEL:
        io.report_issue(
            "{} = {} m/s is above {} m/s. Speeds are in m/s. "
            "Did you enter mm/s?".format(label, value, MAX_VEL),
            level="warning", component=component)
        raise io.ValidationError(
            "{} = {} m/s. The maximum is {} m/s.".format(label, value, MAX_VEL))
    return value

# if not in range rise an error - max 0.25 mm/s

check_speed(v_travel)
check_speed(v_retract)
check_speed(v_cutting)
check_speed(v_plunge)

# Tool parameters as percentages of the tool

if diameter < tool_diameter:
    raise io.ValidationError("Hole diameter is smaller than the tool.")



# n_stepdown = int(math.ceil(depth / target_stepdown)) # actual number of steps down
# target_radius = (diameter - tool_diameter) / 2
# roughing_radius = max(0, target_radius - rad_finish)
# tool_stepover = tool_diameter * target_stepover
# n_rings = int(math.ceil(roughing_radius / tool_stepover))
# stepover = roughing_radius / n_rings

# vectors and points

# center_pl: Plane, list access. One plane for each hole.
if not isinstance(center_pl, (list, tuple)):
    center_pl = [center_pl]                       # one plane given without a list

planes = []
for i, pl in enumerate(center_pl):
    plane = rs.coerceplane(pl)                    # accepts a Plane, returns a Rhino Plane
    if not plane:
        raise io.ValidationError("center_pl[{}] is not a valid plane.".format(i))
    planes.append(plane)

for plane in planes:
    center_pt = plane[0]    # plane = rs.PlaneFromNormal(center_pl[0], center_pl[1])
    x_axis = plane.XAxis
    y_axis = plane.YAxis
    z_axis = plane.ZAxis

# fixed tool orientation
A, B, C = gl.plane_to_abc(center_pt, x_axis, y_axis)

# 0_ Approach

# program_name = "{}_{}".format(krl_name[:17], time.strftime("%y%m%d"))
# krl = kl.KukaKRL(program_name)
# krl.set_tool(TOOL)
# krl.set_base(BASE)
# krl.krl_header(start_pos, MAX_PTP)

# krl.open_fold("MAIN")
# krl.set_velocity(v_travel)



# krl.start_subprogram("MILL_SPIRAL")
# krl.set_velocity(v_travel)  # the subprogram sets its own speed


# # move to z_travel

# pt_travel = rs.CopyObject(center_pt, z_axis* z_travel)

# krl.set_velocity(v_travel)
# krl.lin(krl, z_travel)
# preview_pts.append(pt_travel)

# # move to z_start

# pt_start = rs.CopyObject(center_pt, z_axis* z_start)
# krl.set_velocity(v_retract)
# krl.lin(z_start)
# preview_pts.append(pt_start)


# # Step down

# krl.set_velocity(v_cutting)
# krl.lin(center_pt)
# preview_pts.append(center_pt)

# # dwell 1 second



# for i in range(n_stepdown):

#     stepdown_center = rs.CopyObject(center_pt, z_axis * -i)
#     # spiral down: one helix turn that goes down by one step
#     preview_pts.append(stepdown_center)
#     # spiral to the first ring
#     for j in range(1, n_rings + 1):
#         helix = add_spiral(stepdown_center, z_axis,stepover, stepover, 2, 1, 6)
#         # spiral to horizontal cleaning - conventional milling 
#         # linear move to previous centre point
#         for pt in helix:
#             preview_pts.append(pt)
#     krl.close_fold()


# Final spiral clearance = 0 
# climbing milling

# go to start pt

# spiral down
# spiral_clear = add_spiral(stepdown_center, z_axis, target_radius, target_radius, n_stepdown, depth, 6, -1)



def mill_holes(krl_obj, sub_name, planes, diameter, depth, tool_diameter, target_stepdown,
               step_finish, rad_finish, z_start, z_travel, v_travel, v_retract, v_cutting, v_plunge=None,
               rough_dir=-1, flip_tool=False, target_stepover=0.25, dwell=1.0, approx_dis=0.2,
               component=None):
    """Write ONE KRL subprogram that mills a hole at each plane, with CIRC moves.

    All motions are direct calls to kukalib (krl_obj.lin, krl_obj.circ, ...).
    The subprogram needs no header. The calling program sets tool and base.

    Args:
        krl_obj (kukalib.KukaKRL): program object. The subprogram is added to it.
        sub_name (str): subprogram name (valid KRL name, 24 characters or less).
        planes (list[Rhino.Geometry.Plane]): one plane for each hole. Origin = centre on
            the surface, Z axis = out of the material, in the KUKA base.
        diameter (float): hole diameter, mm.
        depth (float): hole depth, mm, positive.
        tool_diameter (float): tool diameter, mm.
        target_stepdown (float): roughing step down, fraction of tool_diameter.
        step_finish (float): finishing step down between flat levels, fraction of tool_diameter.
        rad_finish (float): radial stock for the finishing pass, mm.
        z_start (float): height above the surface where the cutting speed starts, mm.
        z_travel (float): height above the surface for travel, mm (>= z_start).
        v_travel (float): speed to z_travel, m/s.
        v_retract (float): speed to z_start and for the retract, m/s.
        v_cutting (float): cutting speed, m/s.
        rough_dir (int): roughing direction, -1 clockwise or +1 counter-clockwise,
            seen against the plane Z axis. Finishing is always counter-clockwise.
        flip_tool (bool): turn the tool 180 degrees about its X axis (see kukalib.pose).
        target_stepover (float): radial step between turns, fraction of tool_diameter.
        dwell (float): dwell after the first contact, seconds.
        approx_dis (float): $APO.CDIS in mm, used between chained arcs.
        component (Grasshopper component | None): shows warnings on the component.

    Returns:
        list[str]: the lines of the subprogram (DEF ... END).
    """
    # Validate the parameters
    planes = list(io.require_nonempty_list("planes", planes))
    diameter = io.validate_scalar("diameter", diameter, min_value=0, allow_zero=False)
    depth = io.validate_scalar("depth", depth, min_value=0, allow_zero=False)
    tool_diameter = io.validate_scalar("tool_diameter", tool_diameter, min_value=0, allow_zero=False)
    target_stepdown = io.validate_scalar("target_stepdown", target_stepdown, min_value=0, allow_zero=False)
    step_finish = io.validate_scalar("step_finish", step_finish, min_value=0, allow_zero=False)
    rad_finish = io.validate_scalar("rad_finish", rad_finish, min_value=0)
    z_start = io.validate_scalar("z_start", z_start, min_value=0)
    z_travel = io.validate_scalar("z_travel", z_travel, min_value=0)
    target_stepover = io.validate_scalar("target_stepover", target_stepover, min_value=0, allow_zero=False)
    if z_travel < z_start:
        raise io.ValidationError("z_travel must be >= z_start.")
    v_travel = check_speed(v_travel, "v_travel", component)
    v_retract = check_speed(v_retract, "v_retract", component)
    v_cutting = check_speed(v_cutting, "v_cutting", component)
    v_plunge = v_cutting/2 if v_plunge is None else check_speed(v_plunge, "v_plunge", component) # if not specified, v_plunge is half cutting speed
    if rough_dir not in (-1, 1):
        raise io.ValidationError("rough_dir must be 1 (counter-clockwise) or -1 (clockwise).")
    if diameter <= tool_diameter:
        raise io.ValidationError("Hole diameter must be larger than the tool diameter.")

    # Derived values
    target_stepdown_mm = target_stepdown * tool_diameter
    step_finish_mm = step_finish * tool_diameter
    n_stepdown = int(math.ceil(depth / target_stepdown_mm))          # number of steps down
    step_down = depth / n_stepdown                              # even steps, never above target_stepdown_mm
    print("depth is {}".format(depth), "target_stepdown is {}".format(target_stepdown), "target_stepdown_mm is {}".format(target_stepdown_mm),"n_stepdown is {}".format(n_stepdown))
    print("step_down is {}".format(step_down))
    toolpath_radius = (diameter - tool_diameter) / 2.0          # radius of the tool centre at the wall
    roughing_radius = max(0.0, toolpath_radius - rad_finish)
    n_rings = 0
    if roughing_radius > 0:
        n_rings = int(math.ceil(roughing_radius / (tool_diameter * target_stepover)))
    n_finish = int(math.ceil(depth / step_finish_mm))          # number of finishing levels
    finish_step = depth / n_finish                              # even levels, never above step_finish_mm

    krl_obj.start_subprogram(sub_name)
    krl_obj.add_comment("{}: {} hole(s), diameter {:.1f} mm, depth {:.1f} mm, tool {:.1f} mm".format(
        sub_name, len(planes), diameter, depth, tool_diameter))
    krl_obj.add_comment("the calling program sets tool and base. Positions are in that base.")
    krl_obj.set_approximation(distance=approx_dis)

    for index, plane in enumerate(planes):
        pose = kl.pose(plane, flip=flip_tool)                   # (X, Y, Z, A, B, C)
        origin, abc = pose[:3], pose[3:]
        x_axis = _unit(_xyz(plane.XAxis))
        y_axis = _unit(_xyz(plane.YAxis))
        z_axis = _unit(_xyz(plane.ZAxis))

        krl_obj.open_fold("HOLE {} OF {}".format(index + 1, len(planes)))

        # 0_ Approach
        
        krl_obj.set_velocity(v_travel)
        krl_obj.lin(_add(origin, _mul(z_axis, z_travel)) + abc, approx=None)    # move to z_travel
        krl_obj.set_velocity(v_retract)
        if z_start < z_travel:
            krl_obj.lin(_add(origin, _mul(z_axis, z_start)) + abc, approx=None)  # move to z_start
        krl_obj.set_velocity(v_cutting)
        if z_start > 0:
            krl_obj.lin(origin + abc, approx=None)                               # go to the surface
        krl_obj.wait(dwell)                                                      # dwell

        # 1_ Roughing: plunge at the centre, spiral out, clean circle, back to the centre
        for i in range(1, n_stepdown + 1):
            c = _add(origin, _mul(z_axis, -i * step_down)) # circle centre point
            krl_obj.add_comment("rough step {} of {}".format(i, n_stepdown))
            krl_obj.set_velocity(v_plunge)
            krl_obj.lin(c + abc, approx=None)                                   # step down
            krl_obj.set_velocity(v_cutting)
            if roughing_radius > 0:
                arcs = spiral_arcs(c, x_axis, y_axis, z_axis, roughing_radius, n_rings, rough_dir)
                arcs.append(full_circle(c, x_axis, y_axis, z_axis, roughing_radius, rough_dir))
                for k, (aux, end, ca) in enumerate(arcs):
                    krl_obj.circ(aux, end + abc, ca=ca,
                                 approx=None if k == len(arcs) - 1 else "C_DIS")
                krl_obj.lin(c + abc, approx=None)                                # back to the centre

        # 2_ Finishing: flat circles with clearance 0, counter-clockwise (climb milling).
        # At each level: entry arc to the wall, FINISH_TURNS full circles on the same path.
        for i in range(1, n_finish + 1):
            c = _add(origin, _mul(z_axis, -i * finish_step))
            krl_obj.add_comment("finishing level {} of {}".format(i, n_finish))
            krl_obj.lin(c + abc, approx=None)                                    # centre is cleared
            if roughing_radius > 0:
                krl_obj.lin(_add(c, _mul(x_axis, roughing_radius)) + abc, approx=None)
            arcs = [entry_arc(c, x_axis, y_axis, roughing_radius, toolpath_radius, FINISH_DIR)]
            arcs += [full_circle(c, x_axis, y_axis, z_axis, toolpath_radius, FINISH_DIR,
                                 start_sign=-1)] * FINISH_TURNS
            for k, (aux, end, ca) in enumerate(arcs):
                krl_obj.circ(aux, end + abc, ca=ca, approx=None if k == len(arcs) - 1 else "C_DIS")
            krl_obj.lin(c + abc, approx=None)                                    # back to the centre

        # 3_ Retract
        krl_obj.set_velocity(v_retract)
        krl_obj.lin(_add(origin, _mul(z_axis, z_travel)) + abc, approx=None)

        krl_obj.close_fold()

    krl_obj.end_subprogram()
    return list(krl_obj.subprograms[-1])

# ---------------------------------------------------------------------------
# Component
# ---------------------------------------------------------------------------

if not isinstance(center_pl, (list, tuple)):
    center_pl = [center_pl]                           # one plane given without a list
planes = []
for i, pl in enumerate(center_pl):
    plane = rs.coerceplane(pl)                        # accepts a Plane, returns a Rhino Plane
    if not plane:
        raise io.ValidationError("center_pl[{}] is not a valid plane.".format(i))
    planes.append(plane)

program_name = "{}_{}".format(str(krl_name).strip()[:17], time.strftime("%y%m%d"))
krl = kl.KukaKRL(program_name)
krl.XYZ_DECIMALS = XYZ_DECIMALS

subprogram = mill_holes(
    krl, sub_name, planes, diameter, depth, tool_diameter, target_stepdown, step_finish, rad_finish,
    z_start, z_travel, v_travel, v_retract, v_cutting,
    rough_dir=ROUGH_DIR, flip_tool=FLIP_TOOL, target_stepover=0.25, dwell=DWELL_S,
    approx_dis=APPROX_DIS, component=comp)

# Outputs: the subprogram only, for a larger program
a = subprogram


# b = preview_pts

