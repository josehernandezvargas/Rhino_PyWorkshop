#! python3
# r: shapely>=2.0, fairyfly-therm

"""Thermal sections of printed walls: GH component for development, CLI for batch runs.

The same file works in two ways. All geometry after the toolpaths is done by
libs/sectionlib.py (Rhino-free), so GH and the CLI produce identical sections
and .thmz files.

1. Grasshopper (Rhino 8 Python 3 Script component)
   Connect the layer curves of thermal_patterns.py (one of its outputs a/b/c/d)
   to `curve`. The component groups the curves into layers by height, builds the
   bead footprint of the selected `layer`, cuts a `window_length` (1000 mm)
   section and previews concrete, cavities and boundaries. Optionally it writes:
     - write_thmz: <folder>/<variant_id>_Lxx.thmz (+ .svg) to open in THERM 8;
     - write_job:  <folder>/jobs/<variant_id>.json with the toolpaths of ALL
                   layers, the wall frame, the parameters and the settings, for
                   batch processing without Rhino.

   Inputs:
       curve: toolpath curves (Curve, List Access). All layers or one layer.
       wall_line: optional base line of the wall (thermal_patterns' input_crv).
                  Sets the wall direction; the exterior is on its right-hand
                  side (exterior_side "-y"). Without it the direction is the
                  principal axis of the toolpaths, pointing towards +X.
       layer: layer index to section and preview (int). Default 0.
       variant_id: name of this wall variant (str). Default "variant".
       variant_params: generator parameters as JSON or "key=value; key=value"
                       text (str, List Access allowed). Stored in the job file.
       settings_file: optional JSON settings file (see sectionlib.DEFAULTS;
                      template: `python scripts/thermal_section.py settings`).
       bead_width, corner_style, end_cap, corner_blend, corner_bulge,
       corner_mitre, fuse_gap, tolerance: bead footprint options (as in
                      bead_footprint.py). Override the settings file.
       window_length: length of the cut section along the wall (mm). Default 1000.
       window_start: optional start of the window in wall coordinates (mm);
                     default: centred on the wall.
       exterior_side: "-y" (right of wall_line, default) or "+y".
       cavity_fill: "foam" (solid fill) or "air" (THERM frame cavity).
       folder: output folder. Default: "therm_out" next to the .gh file.
       write_thmz: write the .thmz and .svg of the section (bool).
       write_job: write the job file for batch processing (bool).
   Output:
       concrete: planar surfaces of the printed concrete in the section.
       cavities: planar surfaces of the cavities.
       exterior: exterior boundary polyline(s).
       interior: interior boundary polyline(s).
       window: outline of the cut section.
       metrics: section metrics as "key: value" lines.
       thmz_file: path of the written .thmz (when write_thmz).
       job_file: path of the written job file (when write_job).
       info: summary.

2. Command line (no Rhino; Python >= 3.9 with shapely and fairyfly-therm)
       python scripts/thermal_section.py run JOBS... -o OUT [-c settings.json]
              [--layers all|0,3] [--set key=value ...] [-j 4] [--simulate]
       python scripts/thermal_section.py demo -o OUT
       python scripts/thermal_section.py settings -o settings.json
   JOBS are job files or folders of job files written by the GH component.
   `run` writes one .thmz and .svg per section plus OUT/summary.csv.
   Settings precedence: sectionlib defaults < settings stored in the job file <
   -c file < --layers/--set. `demo` writes synthetic straight-wall jobs
   (approximating thermal_patterns A and D) and runs them, for testing.
   `--simulate` runs THERM on each file (Windows, THERM 8.1 + redistributables).
"""

import os
import sys

if 'ghenv' not in globals():
    # CLI: make libs/ importable the way Grasshopper does (bare module names)
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "libs"))

import iolib as io
import sectionlib as sl


# ---------------------------------------------------------------------------
# Grasshopper
# ---------------------------------------------------------------------------

def _gh_value(name):
    """Value of a GH input, or None when it is missing or unconnected."""
    value = globals().get(name)
    if value is None or (isinstance(value, str) and not value.strip()):
        return None
    if not isinstance(value, str):
        items = io.as_list(value)
        if len(items) == 0:
            return None
    return value


def _gh_overrides():
    """Section settings given on the component (unconnected inputs skipped)."""
    numbers = ("bead_width", "corner_blend", "corner_bulge", "corner_mitre", "fuse_gap",
               "tolerance", "window_length", "window_start")
    texts = ("corner_style", "end_cap", "exterior_side", "cavity_fill")
    out = {}
    for key in numbers:
        value = _gh_value(key)
        if value is not None:
            out[key] = io.to_float(key, io.as_list(value)[0] if not isinstance(value, str) else value)
    for key in texts:
        value = _gh_value(key)
        if value is not None:
            out[key] = str(io.as_list(value)[0] if not isinstance(value, str) else value).strip()
    return out


def run_component():
    import rhinoscriptsyntax as rs
    import printlib as pl

    comp = ghenv.Component
    curves = [c for c in io.as_list(_gh_value("curve")) if c is not None]
    if not curves:
        return dict(info="Connect toolpath curves to curve.")

    settings_file = _gh_value("settings_file")
    overrides = _gh_overrides()
    settings = sl.resolve_settings(sl.load_settings(settings_file) if settings_file else None, overrides)

    layers = sl.group_layers(pl.curves_to_xyz_paths(curves, settings["tolerance"]))
    layer_index = int(io.to_float("layer", _gh_value("layer") if _gh_value("layer") is not None else 0))
    if not 0 <= layer_index < len(layers):
        raise io.ValidationError("layer {} does not exist: the curves form {} layer(s) (0..{}).".format(
            layer_index, len(layers), len(layers) - 1))
    layer = layers[layer_index]

    wall_line = _gh_value("wall_line")
    if wall_line is not None:
        line = rs.coercecurve(wall_line, -1, True)
        a, b = line.PointAtStart, line.PointAtEnd
        frame = sl.Frame.from_line((a.X, a.Y), (b.X, b.Y))
    else:
        frame = sl.Frame.from_points([p for lyr in layers for path in lyr["paths"] for p in path["points"]])
        io.report_issue("No wall_line: wall direction taken from the toolpaths, pointing towards +X. "
                        "Check that the exterior boundary (exterior output) is on the outside.",
                        "remark", comp)

    variant_id = str(_gh_value("variant_id") or "variant")
    name = sl.section_name(variant_id, layer["index"])
    section = sl.build_section(layer["paths"], settings, frame, name)
    section.z = layer["z"]

    out = dict(
        concrete=pl.rings_to_breps(section.world_rings("concrete"), layer["z"], component=comp),
        cavities=pl.rings_to_breps(section.world_rings("cavities"), layer["z"], component=comp),
        exterior=pl.points_to_polylines(section.world_polylines("exterior"), layer["z"]),
        interior=pl.points_to_polylines(section.world_polylines("interior"), layer["z"]),
        window=pl.points_to_polylines(section.world_polylines("window"), layer["z"]),
        metrics=["{}: {}".format(k, v) for k, v in section.metrics.items()],
    )

    write_thmz = io.to_bool("write_thmz", _gh_value("write_thmz") or False)
    write_job = io.to_bool("write_job", _gh_value("write_job") or False)
    written = []
    if write_thmz or write_job:
        folder = _gh_value("folder")
        if not folder:
            gh_path = ghdoc.Path if 'ghdoc' in globals() else None
            if not gh_path:
                raise io.ValidationError("Save the .gh file or connect a folder to write files.")
            folder = os.path.join(os.path.dirname(gh_path), "therm_out")
        os.makedirs(folder, exist_ok=True)
        if write_thmz:
            out["thmz_file"] = sl.write_thmz(section, os.path.join(folder, name + ".thmz"), settings, name)
            sl.write_svg(section, os.path.join(folder, name + ".svg"))
            written.append(out["thmz_file"])
        if write_job:
            job_settings = dict(settings, layers=[layer["index"]])
            variant = sl.make_variant(variant_id, layers, sl.parse_params(_gh_value("variant_params")),
                                      job_settings, frame.as_dict(), source="thermal_section.py (GH)")
            out["job_file"] = sl.save_variant(variant, os.path.join(folder, "jobs"))
            written.append(out["job_file"])

    m = section.metrics
    out["info"] = "{} | layer {} of {} (z={}) | {} mm window: concrete {:.0f} mm2, {} cavities ({}), {} kg/m2{}".format(
        name, layer["index"], len(layers), layer["z"], m["window_length_mm"], m["concrete_area_mm2"],
        m["n_cavities"], m["cavity_fill"], m["printed_mass_kg_m2"],
        "".join("\nwritten: " + w for w in written))
    return out


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------

def _parse_set(items):
    import json
    out = {}
    for item in items or []:
        if "=" not in item:
            raise SystemExit("--set expects key=value, got {!r}".format(item))
        key, value = item.split("=", 1)
        try:
            out[key.strip()] = json.loads(value)
        except ValueError:
            out[key.strip()] = value
    return out


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(prog="thermal_section.py",
                                 description="2D thermal sections of printed walls -> THERM .thmz")
    sub = ap.add_subparsers(dest="cmd", required=True)
    run = sub.add_parser("run", help="process job files written by the GH component")
    run.add_argument("jobs", nargs="+", help="job files or folders of job files")
    run.add_argument("-o", "--out", default="therm_out")
    run.add_argument("-c", "--config", help="JSON settings file")
    run.add_argument("--layers", help="'all' or comma separated layer indices")
    run.add_argument("--set", nargs="*", metavar="KEY=VALUE", help="override settings")
    run.add_argument("-j", "--workers", type=int, default=1)
    run.add_argument("--simulate", action="store_true", help="run THERM on each file (Windows)")
    demo = sub.add_parser("demo", help="synthetic straight-wall jobs -> sample .thmz files")
    demo.add_argument("-o", "--out", default="therm_demo")
    tmpl = sub.add_parser("settings", help="write a settings template")
    tmpl.add_argument("-o", "--out", default="section_settings.json")
    a = ap.parse_args(argv)

    if a.cmd == "settings":
        print("wrote", sl.write_settings_template(a.out))
        return 0
    if a.cmd == "demo":
        jobs = os.path.join(a.out, "jobs")
        for variant in sl.demo_variants():
            sl.save_variant(variant, jobs)
        rows, errors = sl.run_batch(jobs, os.path.join(a.out, "therm"), overrides={"layers": "all"})
    else:
        overrides = _parse_set(a.set)
        if a.layers:
            overrides["layers"] = "all" if a.layers == "all" else [int(i) for i in a.layers.split(",")]
        config = sl.load_settings(a.config) if a.config else None
        rows, errors = sl.run_batch(a.jobs, a.out, config, overrides, a.workers, a.simulate)
    print("{} section(s) written, {} error(s)".format(len(rows), len(errors)))
    for e in errors:
        print("  error:", e)
    return 1 if errors else 0


if 'ghenv' in globals():
    concrete = cavities = exterior = interior = window = metrics = thmz_file = job_file = None
    info = ""
    try:
        _out = run_component()
        concrete = _out.get("concrete")
        cavities = _out.get("cavities")
        exterior = _out.get("exterior")
        interior = _out.get("interior")
        window = _out.get("window")
        metrics = _out.get("metrics")
        thmz_file = _out.get("thmz_file")
        job_file = _out.get("job_file")
        info = _out.get("info", "")
    except Exception as err:
        io.report_issue(str(err), "error", ghenv.Component)
        info = "Error: {}".format(err)
elif __name__ == "__main__":
    sys.exit(main())
