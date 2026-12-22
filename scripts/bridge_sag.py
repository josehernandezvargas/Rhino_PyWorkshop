#! python3

"""Grasshopper script: how filament sags over unsupported areas (bridges, loose ends).

Simplified simulation, no FEM: every bead with nothing below hangs in a catenary
set by one material value, the hang length. The method and its limits are
described in libs/saglib.py.

Inputs:
    layers: toolpath, bottom to top (tree access). Curves, or points with one
        branch per bead. Beads at the same height form a layer, so any tree works.
    bead_width: printed bead width in mm (float).
    layer_height: optional. Bead height in mm (float). Not connected: the typical
        rise between layers.
    material: optional. concrete (default), clay, pla, abs, nylon, or a name such
        as "mortar" (str).
    hang_length: optional. Longest piece of fresh filament, in mm, that hangs from
        the nozzle before it falls off (float). Measure it on your material: the
        value used when not connected is only a placeholder.
    sample_dist: optional. Spacing in mm of the points on hanging beads (float).
        Not connected: a quarter of the bead width.
    show_mesh: optional. False skips the mesh on heavy prints (bool, default True).
Outputs:
    curves: sagged toolpaths, one per branch {layer; bead}.
    sag: drop of every vertex of `curves` in mm, same branches.
    width: bead width at every vertex of `curves` in mm, same branches. A bead that
        stretches gets narrower. With `curves` it fits filament_mesh.py.
    mesh: filament mesh coloured by sag. Green stays put, yellow to orange sags up
        to one layer height or more, red would break.
    report: every hanging area with its layers, span and sag.
"""

__author__ = "jose hernandez vargas"
__version__ = "2026-12-22"

import Rhino.Geometry as rg
import rhinoscriptsyntax as rs
from ghpythonlib import treehelpers as th

import gcodelib as gcl
import iolib as io
import printlib as pl
import saglib
import supportlib as sl

ghenv.Component.Name = "Bridge sag"
COMPONENT = ghenv.Component


def _optional_float(name):
    value = io.optional_input(globals(), name)
    return None if value is None else io.to_float(name, value)


# PROMOTE TO LIBS (to evaluate): local helper, suggested destination in brackets.
def _branches(tree):
    """Branches of a tree-access input as lists; a plain list or item is one branch. [iolib]"""
    if hasattr(tree, "BranchCount"):
        return [list(tree.Branch(i)) for i in range(tree.BranchCount)]
    return [io.as_list(tree)]


def _paths(branch, target_distance):
    """Point lists of one branch: its curves, or its points as one bead."""
    items = [item for item in branch if item is not None]
    points = [rs.coerce3dpoint(item) for item in items]
    if points and all(p is not None for p in points):
        return [points]
    paths = []
    for item in items:
        curve = rs.coercecurve(item)
        if curve is None:
            raise io.ValidationError("layers must hold curves or points (got {}).".format(type(item).__name__))
        ok, polyline = curve.TryGetPolyline()
        paths.append(list(polyline) if ok else list(gcl.curve_to_points(curve, target_distance)))
        if not ok and curve.IsClosed:
            paths[-1].append(paths[-1][0])
    return paths


curves = sag = width = mesh = None
w = io.validate_scalar("bead_width", io.to_float("bead_width", io.optional_input(globals(), "bead_width")),
                       min_value=0, allow_zero=False)
h = _optional_float("layer_height")
step = _optional_float("sample_dist")
profile = sl.get_material_profile(io.optional_input(globals(), "material"),
                                  hang_length=_optional_float("hang_length"))

paths = [path for branch in _branches(io.optional_input(globals(), "layers"))
         for path in _paths(branch, step or w / 4.0) if len(path) > 1]
if not paths:
    raise io.ValidationError("layers has no curves or points.")

result = saglib.simulate_sag(saglib.layers_from_paths(paths, 0.25 * h if h else 0.05 * w),
                             w, profile, layer_height=h, sample_dist=step)

curves = th.list_to_tree([[[rg.PolylineCurve([rg.Point3d(*p) for p in path])] for path in layer]
                          for layer in result.points])
sag = th.list_to_tree(result.sags)
width = th.list_to_tree(result.widths)
if io.to_bool("show_mesh", io.optional_input(globals(), "show_mesh", True)):
    mesh = pl.sag_filaments(result)
report = "\n".join(result.report_lines())

io.report_issue(result.summary(), level="warning" if result.broken_count else "remark", component=COMPONENT)
for warning in result.warnings:
    io.report_issue(warning, component=COMPONENT)
