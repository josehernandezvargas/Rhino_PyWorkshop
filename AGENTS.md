# Rhino_PyWorkshop — Research Summary & Agent Guidelines

This document is a research summary of the repository plus a practical playbook for
coding agents (Claude Code, Codex, or others) working in it. Read this before making
non-trivial changes — the runtime environment here has sharp edges that are easy to
trip over silently (no test suite, no way to execute most of the code outside Rhino,
an implicit import convention that isn't declared anywhere in code).

## 1. What this repository is

`Rhino_PyWorkshop` is a personal collection of Python tools for **Rhino 3D /
Grasshopper (GH)**, focused on digital fabrication: parametric geometry generation,
image/surface-driven pattern control, and machine-code export for both desktop FFF/FDM
3D printers (G-code) and an industrial KUKA robot arm (KRL). It is not a packaged
Python library or application — it's a working set of Grasshopper Python (GHPython)
components plus a shared helper library that those components import.

Two top-level folders matter:

- **`libs/`** — shared helper modules imported by scripts. Domain-organized (geometry
  math, curve ops, print-path prep, G-code assembly, KUKA KRL assembly, surface/image
  sampling, file I/O + validation), not class-hierarchy-organized.
- **`scripts/`** — individual Grasshopper Python components. Each file is the body of
  one GHPython component on some `.gh` canvas (not included in this repo — only the
  script bodies are version-controlled). Each script reads GH-supplied inputs as bare
  global variables and assigns outputs the same way.

A third folder, **`machine_settings/`**, holds JSON machine profiles (build volume,
nozzle diameter, G-code flavor) consumed by the G-code export path.

`REPO_DOCUMENTATION.md` in the repo root is an academic-report-oriented summary
(capabilities, evidence suggestions). This file is oriented at agents that need to
*edit* the code safely and efficiently.

## 2. Runtime environment — read this before writing any code

This is the single most important section. Getting this wrong produces code that
looks correct, compiles, and is subtly or completely broken in Grasshopper.

### 2.1 Rhino 8's embedded CPython 3.9, not IronPython

Every script starts with a `#! python3` shebang and the code relies on f-strings,
`from __future__ import annotations`, `str | Path` type hints, `pathlib` and
`1_000_000` literals: this repo targets the **CPython 3.9 runtime of the Rhino 8
*Script* component** (`%USERPROFILE%\.rhinocode\py39-rh8`), not the legacy
IronPython 2.7 GHPython component. `iolib.py` cannot even be imported under
IronPython 2.7. Do not write Python-2-compatible code or avoid Python 3 syntax "for
IronPython" — an earlier version of this file said the runtime was IronPython; that
was wrong.

Every file in `libs/` except `iolib.py` imports `rhinoscriptsyntax`, `Rhino`, and/or
`Grasshopper` at module scope. These packages only exist inside Rhino. **None of these
modules can be `import`-ed or executed in a plain CPython session** — attempting to
`import geometrylib` from a normal `python` shell will raise `ModuleNotFoundError:
rhinoscriptsyntax` immediately.

- `iolib.py` is the **one exception**: pure standard library + optional `openpyxl`,
  no Rhino imports. It is fully importable and testable in plain CPython.
- `beadlib.py` is likewise Rhino-free (shapely + `iolib`) and has headless tests in
  `tests/test_beadlib.py`. Its Rhino side (curves in, Breps out) is
  `printlib.bead_footprint`, which imports `beadlib` inside the function so that
  `printlib` stays importable on Rhino installs without shapely. Keep that import local.
- Everything else can be **syntax-checked** headless (`python -m py_compile
  path/to/file.py`) and its Rhino-free logic can be exercised by importing the real
  module against stub `rhinoscriptsyntax`/`Rhino`/`System` modules (see §2.4).
- The installed rhinoscriptsyntax source is at
  `%USERPROFILE%\.rhinocode\py39-rh8\site-rhinopython\rhinoscript\`. Check it
  before assuming what an `rs.*` call returns: e.g. `rs.ColorRGBToHLS` actually returns
  `(H, S, L)`, `rs.OffsetCurve`/`rs.JoinCurves` return *lists* of GUIDs, and
  `rs.coerceguid` accepts a one-element list (which is why passing a `JoinCurves`
  result straight into another `rs.*` call usually works).

### 2.2 Grasshopper's implicit globals

GHPython components receive their inputs as bare global variables injected by
Grasshopper at run time (matching the component's named input parameters on the
canvas), and produce outputs the same way (assigning to variables Grasshopper reads
back out by name, e.g. `a`, `preview`, `previewpts`). Two additional names are always
injected:

- `ghenv` — the component wrapper; `ghenv.Component.AddRuntimeMessage(level, msg)` is
  the standard way to surface warnings/errors on the GH canvas.
- `ghdoc` — the active GH document; `ghdoc.Path` is used to resolve output directories
  relative to the `.gh` file.

**Static analysis / linters will flag `ghenv`, `ghdoc`, and every GH input variable
(e.g. `toolpath`, `nozzle`, `filename`) as "undefined name."** This is normal and
expected for every script in this repo — it is not a bug to fix. Do not add
`# noqa` comments or reorganize code to "fix" these; they are correct as-is.

Consequences for editing scripts:

- **Never rename a script's top-level input/output variable names** unless you are
  also updating the corresponding `.gh` file (which is not in this repo, so in
  practice: don't rename them). The GH canvas wires named parameters to these exact
  Python names; a rename silently breaks the component the next time someone opens it
  in Rhino, with no error until then.
- Optional inputs are conventionally handled with `try: x = float(x) except NameError:
  x = default` or `x if 'x' in globals() else default` — this pattern means "the GH
  input wasn't connected." Preserve it; don't replace with `.get()`-style code that
  assumes a dict.

### 2.3 The import convention: bare top-level modules, not a package

Despite `libs/__init__.py` existing (and now exporting `iolib`'s functions), **no
script in `scripts/` imports through the `libs` package**. Every script does e.g.:

```python
import geometrylib as gl
import curvelib as cl
import printlib as pl
import gcodelib as gcl
import kukalib as kl
from srflib import sample_surface_color
```

This works because Grasshopper appends the `libs/` folder directly to `sys.path` at
run time (external to this repo — a GH component or Rhino plugin setting), so every
module in `libs/` is importable as a top-level name, and modules within `libs/`
import each other the same bare way (e.g. `curvelib.py` does `import geometrylib as
gl`, not `from . import geometrylib` or `from libs import geometrylib`).

**Implications for agents:**

- When adding a new function to `libs/`, add it as a top-level function/class in the
  relevant flat file — do not introduce subpackages or relative imports; they will
  not resolve the same way the GH-injected `sys.path` does, and there is no
  way to test that assumption without opening Rhino.
- When you rename or move a function between `libs/` files, you must **grep the
  entire `scripts/` directory** for every call site (`pl.old_name`, `from printlib
  import old_name`, etc.) and update each one. There is no import system that will
  catch a missed call site for you — it fails silently at GH-canvas-run time, not at
  edit time.
- Cross-module dependencies inside `libs/` currently look like this (leaf → dependent):
  `iolib` ← `geometrylib` ← `curvelib`, `srflib` ← `printlib`, `gcodelib`; `printlib`
  also imports `gcodelib` (for the shared `gcodeline`/flow logic) and `curvelib` (for
  `centercrv`, `curveselfintersection`). `beadlib` depends only on `iolib` (+ shapely)
  and is imported lazily by `printlib.bead_footprint`; `supportlib` depends only on `iolib`
  and is imported lazily by `printlib`; `saglib` depends on `iolib` and `supportlib`. Keep this a DAG — `gcodelib.py` and
  `kukalib.py` must never import `printlib.py` or `curvelib.py` back, or you'll create
  a cycle.

### 2.4 No test suite, no CI, no way to execute geometry code headless

There is no general `pytest`/`unittest` suite in this repo, and there cannot easily be
one for the `libs/` files that touch Rhino. The exception is `tests/test_beadlib.py`
(run `python tests/test_beadlib.py`; needs shapely), which covers `beadlib.py`. Practical verification tiers, in order of
what's actually available to an agent:

1. **Syntax check** (`python -m py_compile <file>`) — catches typos, indentation,
   bad renames, mismatched parens/f-strings. Always do this on every touched file
   before considering a change done.
2. **Pure-logic smoke test** — for functions whose *body* does not call
   `rs.*`/`Rhino.*`/`gh.*` (e.g. `geometrylib.lerp`, `minmaxcap`, `srflib._gradient_factor`,
   `gcodelib.calculate_flow`, `gcodelib.is_within_build_volume`, all of
   `kukalib.KukaKRL`, anything in `iolib.py`). The module-level
   `import rhinoscriptsyntax` makes the real modules unimportable in plain CPython, so
   either copy the function body into a throwaway script, or — better, because it
   exercises the real code — create stub modules in a scratch folder
   (`rhinoscriptsyntax.py` with a module-level `__getattr__` that raises
   `NotImplementedError`, `Rhino.py` with empty `Geometry.Surface`/`Geometry.Brep`
   classes, a `System/` package with `Guid` and `Drawing.Bitmap`), put that folder and
   `libs/` on `sys.path`, import the real modules and monkeypatch the few `rs.*`
   functions a test needs. Delete the scratch files afterwards.
3. **Manual Grasshopper run** — the only way to verify anything that touches curve/surface
   geometry, GH component messaging, or file output. This repo's maintainer has Rhino
   installed and can do this; an agent generally cannot. **When you cannot run this
   tier yourself, say so explicitly** rather than claiming a change is verified — flag
   exactly which components/scripts need a manual re-test and why (e.g. "this changes
   the emitted G-code line order for X.py, please re-run the GH component and diff the
   output file").

### 2.5 Line endings & style

The checkout has `core.autocrlf=true`, so git normalises line endings on commit, but on
disk the files are mixed: some are CRLF, some LF. Preserve whatever the file you are
editing already uses (a `git checkout -- <file>` rewrites it as CRLF); the
"LF will be replaced by CRLF" warning is expected, not an error.
Indentation and quote style are inconsistent across files (mix of `return(x)` and
`return x`, single/double quotes, f-strings vs `.format()` vs `%`) — match the
*surrounding* file's existing style rather than imposing a repo-wide style pass
unless specifically asked to.

## 3. Architecture reference

### 3.1 `libs/` — current state

| File | Role | Rhino-dependent? |
|---|---|---|
| `iolib.py` | CSV/XLSX read/write **and** shared input validation (`ValidationError`, `report_issue`, `is_number`, `as_list`, `to_float`, `to_bool`, `to_colour`, `match_count`, `optional_input`, `require_list`/`require_nonempty_list`, `validate_scalar`, `validate_type`). The only pure-CPython file. | No |
| `geometrylib.py` | Interpolation (`lerp`, `lerp_bias`, `invlerp`, `remap`, `lerppts`, `value_at` for samples along a length, numbers or tuples), clamping (`minmaxcap`/`minmaxcaplist`), `bbox_bounds`, angle math (`shortestangle`, `absoluteangle`, `plane_to_abc`), `timestamp`, `normalize_pattern`, `flattenlist`, and `validate_input` (thin wrapper over `iolib.validate_type`). Leaf module — no other `libs/` dependency besides `iolib`. | Yes |
| `curvelib.py` | Curve construction/measurement helpers: `centercrv`/`centercrv_dir`, `divide_crv_equal`, `bboxplanedomain`, `curveselfintersection`/`curveselfintersection2`, `sort_curves_z`, `spiralise`, `rounded_rectangle`, `offset_crv_both_sides`, `polyline_vertex_lengths`/`value_positions` (where per-point values sit along a curve), etc. Imports `geometrylib`, `iolib`. | Yes |
| `printlib.py` | Print-path prep: `centerobject`, `leveltoplatform`, `selfclosestpt2`, `slice_brep_uniform` (older `rs.AddSrfContourCrvs`-based slicer, currently unused by any script), `stack_curves_by_pattern`, `materialestimation` (FFF/3DCP volume-from-length estimate), `filament_boxes` (one coloured box per segment, widths and colours per point or fixed) with `support_filaments` (coloured by `supportlib` class) and `sag_filaments` (a `saglib.SagReport` coloured by sag), which import `supportlib`/`srflib` locally, `bead_footprint` (Rhino adapter for `beadlib`: curves/GUIDs in the layer plane -> planar Breps, outlines, areas and optional island Breps per branch; bead width from `machine_settings/` via `gcodelib.load_machine_properties` when not given). `gcodeline` here is a **thin re-export of `gcodelib.gcodeline`** — kept only because `ultimaker_standalone.py` still calls `pl.gcodeline`. Imports `curvelib`, `geometrylib`, `gcodelib`, `iolib`. | Yes |
| `gcodelib.py` | The shared, machine-agnostic G-code module (rebuilt — see §4). Machine-profile abstraction (`load_machine_properties`, `is_within_build_volume` — supports both rectangular `x/y/z` and radial/delta `r/h` build volumes), `calculate_flow` (canonical formula), `gcodeline`/`travel_move`/`print_move`/`retract`/`unretract`, `purge_duplicate_points`/`purge_collinear_points`/`center_points_to_origin`, `curve_to_polyline_points`/`curve_to_points`, `build_header`, `save_gcode_file`, and a `GCodeLib` class wrapping the stateful per-run workflow (`get_part_dims`, `check_print`, `add_header`, `save`). Imports `geometrylib`, `iolib`. | Yes |
| `kukalib.py` | `KukaKRL` class: KRL program assembly (`krl_header`; motions `ptp`, `ptp_pose` (Cartesian, S/T), `ptp_rel`, `lin`, `lin_rel` (#BASE/#TOOL, rotations), `circ`/`circ_rel` (CA), a `start_spline`/`spl`/`slin`/`scirc`/`end_spline` block; settings `set_velocity`, `set_acceleration`, `set_approximation`, `set_orientation_mode`, `set_ptp_velocity`/`set_ptp_acceleration`; `set_output`, `wait`, fold/comment helpers), tool/base/velocity validation (delegates to `iolib.validate_scalar`), safe filename truncation on write (`write_file`). Module functions `pose`/`poses`/`arc_poses` turn Rhino planes, points and arcs (duck-typed, ids via a lazy `rhinoscriptsyntax` import) into the `(X, Y, Z, A, B, C)` tuples the motions take; `abc_from_axes`/`axes_from_abc` are the KUKA ZYX angle maths. Imports `iolib`. | No (pure string assembly + file I/O; importable and tested headless with stand-in Rhino objects) |
| `beadlib.py` | Printed-filament footprint from toolpath centrelines: `BeadOptions` (`bead_width`, `corner_style`, `end_cap`, `corner_blend`, `corner_bulge`, `corner_mitre`, `fuse_gap`, `union`, `tolerance`), the `CORNERS` registry with `register_corner` (`round`, `mitre`, `bevel`, `blend`, `bulge`), `sweep_constant`/`sweep_variable`, `fillet_polyline`, `densify`, `turn_angles`/`windowed_turn`, `footprint`, `islands` (regions enclosed by the bead), `close_gaps`, `rings`, `width_from_flow`. The footprint is a disc sweep of the whole polyline (shapely/GEOS buffer), never a two-sided offset. Imports `iolib` and shapely only. | No (tested headless in `tests/test_beadlib.py`) |
| `supportlib.py` | Overhang/bridge/unsupported check of layered toolpaths, a Python port of gcode-review's `src/analysis/support.ts` + `materials.ts` (keep the two in step: same profile ids and values, same classes, same colours). `MATERIAL_PROFILES` (concrete default: 20 deg, bridge 0, unsupported 5 mm), `get_material_profile` (overrides, optional `max_overhang_pct` limit), `analyze_support(layers, bead_width, profile)` -> `SupportReport` (`classes` nested like the input, `groups`, `stats` incl. `max_overhang_pct`, `warnings`, `summary()`, `report_lines()`), `CLASS_COLORS`. Shared with `saglib`: `layer_paths`, `BeadIndex` (what lies under a point) and the `hang_length` profile value (not in gcode-review). Pure Python + `iolib`. | No (tested headless in `tests/test_supportlib.py`) |
| `saglib.py` | Simplified sagging over unsupported areas, no FEM: `simulate_sag(layers, bead_width, profile)` -> `SagReport` (`points`, `sags`, `widths`, `broken` nested like the input, `runs`, `regions()`, `summary()`, `report_lines()`), closed forms (`catenary_sag`, `max_span`, `hold_length`, ...) and `layers_from_paths` (group loose paths by height). The default hang lengths are placeholders, not measurements. Imports `iolib`, `supportlib`. | No (tested headless in `tests/test_saglib.py`) |
| `srflib.py` | Image/surface sampling and pattern generation: `sample_surface_color`, `image_color_at` (image colour at a normalised UV, for callers that already did the closest-point search), `closest_srf`, `remap_rgb_channels`, `evaluate_parameter` (fixed/image/gradient sourcing — see §5 for a **known gap**), `get_division_parameters`, `build_alternating_polylines`, `generate_pattern_stack`, `build_gradient_pattern`/`build_stack_pattern` (share a private `_gradient_factor` helper), colour gradients `gradient_colour`/`argb_to_color` (ARGB tuples from `iolib.to_colour`). Imports `geometrylib`, `iolib`. | Yes |

`libs/__init__.py` only re-exports `iolib`'s public names (CSV/XLSX + validation) —
it is **not** used as an import path by any script (see §2.3); treat it as documentation
of `iolib`'s public surface, not a functional package boundary.

### 3.2 `scripts/` — catalog by purpose

- **G-code export (Ultimaker/Wasp FFF)**: `ultimaker.py` (canonical, rebuilt to call
  `gcodelib`), `ultimaker_speeds.py` (velocity-list variant, also rebuilt),
  `wasp_delta.py` (delta/radial printer, uses the `GCodeLib` class), `generic_gcode.py`
  (minimal machine-agnostic exporter, deliberately has no header/temps/retraction).
  `duet3d_delta.py` (Duet3D delta, RepRapFirmware: `single`, `double` (T0/T1 stacking)
  and `mixing` (per-point `M567` ratios, E0 mixing screw fixed at 1) modes; replaces the
  legacy DeltaGcode_single/double GH components; its "PROMOTE TO LIBS" section lists
  helpers meant to move into `libs/`).
  `ultimaker_standalone.py` and `ultimaker_contained.py` are **deliberately excluded**
  from the shared-module consolidation — see §4 and §6.1. Do not "clean up" these two
  without explicit instruction.
- **KUKA robotic deposition**: `kuka.py` — the best example in the repo of a script
  properly delegating to its library (`kukalib.KukaKRL`); includes its own
  well-structured GH-input validation layer and two material-estimation functions
  (`estimate_print_volume`, `estimate_material_requirements`) that are still
  script-local (candidates for promotion into `kukalib.py` — not yet done, see §6.2).
- **Pattern generation (porous/truss/thermal walls)**: `porous_triangular.py`,
  `porous_DC26.py`, `porous_test_patterns.py`, `sampled_porous_pattern.py`,
  `sampled_triangles.py`, `sampled_triangles_columns.py`,
  `sampled_freeform_triangles.py` (large, ~2500 lines — the most evolved member of
  this family), `biofab_porous_pattern.py` (polycurve-aware zig-zag stack),
  `thermal_patterns.py`, `e3d_wall.py`/`e3d_wall_test.py`. These share
  substantial duplicated logic (parameter-evaluation dispatch, wall-opening geometry,
  curve-stacking, brep-slicing) that has **not yet** been elevated into `libs/` — see
  §6.2.
- **Geometry/utility**: `spiraliser.py`, `filament_mesh.py` (per-vertex
  `width`/`height`/`colours`), `filament_points.py` (points + per-point values -> the
  mesh's inputs), `mixing_colours.py` (mixing value -> colour, 0 = E1 / 1 = E2 as in
  `duet3d_delta.py`), `adaptive_slicing.py`,
  `img_projection.py`, `bead_footprint.py` (thin script over `printlib.bead_footprint`;
  inputs `curve, bead_width, corner_style, end_cap, corner_blend, corner_bulge,
  corner_mitre, fuse_gap, union, tolerance, plane, machine`, outputs `surfaces,
  outlines, areas, islands, info`. Islands are computed only when the component has
  an output named `islands`. `curve` must be set to List Access; the script warns
  otherwise).

### 3.3 `machine_settings/`

Three JSON profiles today: `ultimaker2.json` (`type: cartesian`, `build_volume: {x,y,z}`,
`nozzle_diameter`, `gcode_flavour: UltiGCode`), `wasp.json` (`type: delta`,
`build_volume: {r,h}`, same flavour) and `duet3d_delta.json` (`type: delta`, r 215,
h 700, `gcode_flavour: RepRapFirmware`, no `nozzle_diameter`: nozzles are swapped). `gcodelib.load_machine_properties(machine_id)`
resolves a bare id (e.g. `"ultimaker2"`) against this folder; pass a full `.json` path
instead if you need a profile outside this folder. No material-property JSON files
exist yet (referenced by `kuka.py`'s `estimate_material_requirements` as a
runtime-supplied GH input path, not a repo file).

## 4. What changed in the most recent refactor pass (context for future work)

A phased consistency/deduplication refactor addressing six goals (validation tooling
in `iolib`, "libs shouldn't overlap," G-code generalization, KUKA material estimation,
elevating duplicated script logic, and an analysis of folder-per-function
restructuring) was scoped into 6 phases; **phases 0–3 are complete**, phases 4–5 are
not yet started. Completed work, briefly:

- **Phase 0**: removed two accidental dead imports from `curvelib.py`.
- **Phase 1**: built `iolib.py`'s validation module and migrated
  `geometrylib.validate_input`, `kukalib`'s percent/tool/base checks,
  `srflib.remap_rgb_channels`, `printlib.slice_brep_uniform`, and
  `curvelib.rounded_rectangle`/`divide_crv_equal` to use it, with unchanged public
  signatures.
- **Phase 2**: removed the byte-identical `curveselfintersection` duplicate between
  `curvelib.py`/`printlib.py`; fixed a real bug in `geometrylib.minmaxcaplist` (was
  clamping the same value for every list item); added `geometrylib.bbox_bounds` and
  deduplicated three independent bbox-corner-extraction call sites; fixed a real bug
  in `srflib.build_gradient_pattern` (was returning `2N` items instead of `N`) while
  extracting a shared `_gradient_factor` helper; fixed `kukalib.write_file` checking
  the wrong variable's length before truncating filenames.
- **Phase 3**: rebuilt `gcodelib.py` from a mostly-unused, partially-broken class
  (`save()` referenced an undefined variable; `check_print()` hardcoded a `223` buildplate
  bound instead of reading it from the machine profile, and only supported rectangular
  builds) into the shared module described in §3.1, then rewrote `ultimaker.py`,
  `ultimaker_speeds.py`, `wasp_delta.py`, and `generic_gcode.py` to call into it instead
  of each re-implementing header/flow/save/retraction logic independently.

**Important, explicit exclusions** (do not "fix" these without asking first):

- `ultimaker_standalone.py` is currently byte-identical to `ultimaker.py`, but it is
  a **deliberate, separate self-contained script** (per repo maintainer), not an
  accidental duplicate — do not delete or merge it.
- `ultimaker_contained.py` is a documented "self-contained experimental alpha" that
  intentionally reimplements geometry/G-code helpers locally instead of importing
  `libs/` — left untouched by design.
- `printlib.gcodeline` still exists (as a one-line re-export of
  `gcodelib.gcodeline`) specifically because `ultimaker_standalone.py` depends on it;
  don't delete it while that script still calls `pl.gcodeline`.

The folder-per-function restructuring question (splitting each `libs/*.py` into a
folder with one file per function) was analyzed and **rejected** — it would conflict
with the bare-module import convention (§2.3), add import-path risk for
little benefit at this codebase's current size (largest file ~340 lines), and doesn't
improve the Rhino-only testing constraint either way. Don't propose it again without
a materially different justification (e.g. a single file growing past ~1000 lines).

## 5. Known technical debt / good next targets

If asked to continue this repo's consolidation work, these are the highest-value,
already-scoped-out targets (not yet implemented):

1. **KUKA material estimation** (`scripts/kuka.py` → `libs/kukalib.py`): move
   `estimate_print_volume`/`estimate_material_mass`/`_resolve_machine_profile` from
   script scope into `kukalib.py` as plain functions. The script also re-declares
   `kukalib`'s speed/PTP caps (`MAX_LIN_SPEED_MM_S`, `PTP_WARN_PERCENT`,
   `PTP_MAX_PERCENT`) and `iolib`'s `_is_number`/`_require_list` helpers — collapse
   those in the same pass, and reconcile the defaults (a default PTP of 20 % currently
   trips the 10 % warning on every run). The earlier note about a missing
   `import json` is obsolete: profiles now load through
   `gcodelib.load_machine_properties`.
2. **Elevate duplicated pattern-generation logic** into `libs/` (`srflib.py`/
   `curvelib.py`): the `_gradient_factor`/`_coerce_axis_value`/`evaluate_parameter`
   trio is independently reimplemented (with `gradient_stops`/`composite` modes that
   `srflib.evaluate_parameter` doesn't have yet) across `porous_triangular.py`,
   `sampled_triangles.py`, `sampled_triangles_columns.py`, and
   `sampled_freeform_triangles.py` — this is the single largest remaining duplication
   surface in the repo (~150–250 near-identical lines × 3–4 files for the
   parameter-config validation alone). `add_wall_opening`, curve-stack construction,
   and brep-to-Z-ordered-contour-rows logic are each duplicated 3–5 times across the
   same family plus `e3d_wall.py`/`e3d_wall_test.py`/`sampled_triangles_columns.py`.
3. **`e3d_wall.py` vs `e3d_wall_test.py`**: ~50% verbatim-duplicated (differ mainly in
   `build_contactlines` and its sub-helpers) — flagged as its own scoping exercise
   rather than a quick fix, since deciding what's shared vs. script-private needs a
   deliberate design pass.
4. Several scripts have local reimplementations that already exist in `libs/` and
   just need a call-site swap: `spiraliser.py` reimplements `curvelib.spiralise`
   and duplicates `curvelib.sort_curves_z`'s purpose; `img_projection.py`
   reimplements `srflib.closest_srf` verbatim (it imports `geometrylib` but never
   `srflib`); `filament_mesh.py`'s `create_rounded_rectangle` is a RhinoCommon port of
   `curvelib.rounded_rectangle` and contains ~60 lines of dead/unreachable code after
   its first `return` statement.

## 6. Guidelines for coding agents working in this repo

### 6.1 Before touching anything

- **Grep before you rename or delete.** Any function in `libs/` may be called from
  any script via the bare-import convention — a rename that looks locally complete
  can still break a script you didn't open. Search all of `scripts/` (not just the
  ones you're actively editing) for the old name before finalizing.
- **A file that "looks like" a duplicate might not be one.** `ultimaker_standalone.py`
  looked byte-identical to `ultimaker.py` and was still deliberately excluded from
  consolidation per the maintainer. When you find apparent duplication, especially in
  a script whose docstring calls it "experimental," "alpha," or "self-contained,"
  **ask before deleting/merging** rather than assuming it's dead weight.
- **Preserve GH component input/output variable names exactly.** These are the
  contract with an external `.gh` file this repo doesn't contain. Internal helper
  function names can be freely renamed; top-level script globals that GH reads/writes
  cannot.

### 6.2 While making changes

- **Preserve exact numeric/string output, not just "equivalent" logic**, when
  refactoring G-code or KRL generation. This codebase has real quirks that look like
  bugs but are existing, load-bearing behavior — e.g. one script's main loop emits a
  `G1` move with no extrusion value on alternate branches instead of the `G0` you'd
  expect from a "travel move" reading of the surrounding code. When consolidating such
  logic into a shared helper, either verify the helper reproduces the exact original
  call shape, or call the low-level primitive (`gcodeline(...)`) directly rather than
  forcing the code through a higher-level convenience wrapper (`travel_move`/
  `print_move`) that doesn't fit the specific case. Getting this wrong changes the
  physical machine's motion/extrusion behavior, not just code style.
- **Keep the `libs/` dependency graph a DAG.** Check what a target file already
  imports before adding a new cross-import; `gcodelib.py` and `kukalib.py` are
  currently leaf-adjacent (only depend on `geometrylib`/`iolib`) — don't have them
  import `printlib`/`curvelib` back.
- **New validation should go through `iolib`'s helpers**
  (`is_number`, `as_list`, `to_float`, `to_bool`, `require_list`/`require_nonempty_list`, `validate_scalar`,
  `validate_type`, `ValidationError`, `report_issue`) rather than hand-rolling a new
  `isinstance`/`raise ValueError` pattern — this repo had 6+ independently
  reimplemented versions of the same numeric-range check before the Phase 1 cleanup;
  don't reintroduce a seventh.
- **`report_issue(message, level, component=None)`** is the standard way to emit a GH
  warning/error with a headless-safe fallback (prints instead of calling
  `ghenv.Component.AddRuntimeMessage` when no `component` is passed). Use it — and its
  `component=` parameter — instead of hardcoding `ghenv.Component.AddRuntimeMessage(...)`
  or a bare global `ghenv` reference inside library code (library code should not
  assume it's running inside a live GH component; scripts calling into it can pass
  `ghenv.Component` explicitly).
- **Match the surrounding file's style** (quote choice, `return(x)` vs `return x`,
  f-string vs `.format()`) rather than reformatting unrelated lines in a file you're
  touching for one specific change — these files have inconsistent style baked in
  from years of incremental edits, and an unrelated reformat makes the diff harder to
  review.

### 6.3 Verifying your work

- Run `python -m py_compile <every touched file>` as a baseline — always, for every
  change, including changes to `iolib.py`.
- For pure-math/pure-string logic changes, write and run a small standalone smoke
  test (copy just the function bodies you changed into a scratch script, assert
  expected outputs, delete the scratch script afterward) before declaring the change
  correct. Don't rely on "it looks right" for anything with a formula, an off-by-one
  risk, or a branch condition.
- **State plainly what you could and couldn't verify.** Anything touching curve/
  surface/mesh geometry, GH component messaging, or the exact byte content of a saved
  `.gcode`/`.src` file needs a manual Grasshopper run to confirm — you very likely
  cannot do this yourself. Say so explicitly rather than reporting the task as fully
  verified. When a change alters *output values* (not just code location — e.g. a bug
  fix that changes what a function returns for the same input), call that out
  specifically as something the next manual GH test needs to check, since it's easy
  to miss in a large diff.
- If your change is broad (many files, a new shared module, several rewritten
  scripts), prefer landing it in small, independently-revertible phases over one
  large commit — this repo has no CI safety net, so the ability to bisect by hand
  matters more here than in a tested codebase.

### 6.4 Scope discipline

- This repo has accumulated substantial uncommitted/in-progress work at any given
  time (check `git status` before starting — don't assume a clean tree). Only touch
  files relevant to the requested task; don't opportunistically "clean up" adjacent
  files you notice are messy unless asked.
- When a task is large enough to plausibly need phasing (e.g. "deduplicate the
  pattern-generation scripts," §5 item 2), confirm scope and sequencing with the user
  before generating a large diff — the six-phase structure used for the `gcodelib`
  consolidation (§4) is a reasonable template: land the shared library changes,
  verify, then migrate call sites script by script.

## 7. Review log

### 2026-09-18 — bug review before expanding functionality

Fixed (headless-verified where possible, all still need a GH re-run):

- `srflib`: bitmaps given as a path are now cached per file (were re-opened, never
  disposed, once per sampled point); pixel indices clamped; `as_hsl=True` returned
  `(H, L, S)` while documenting `(H, S, L)`; `evaluate_parameter` now shares
  `_gradient_factor` (`GRADIENT_MODES`) so every gradient shape is accepted everywhere;
  `build_stack_pattern` delegates to `build_gradient_pattern`; the division walk in
  `get_division_parameters` raises instead of looping forever on a non-positive step.
- `printlib`: `stack_curves_by_pattern` validated (a pattern letter other than A/B or a
  zero layer height looped forever); `selfclosestpt2` window fixed at both ends;
  `leveltoplatform`/`centerobject` raise a clear error when no bounding box exists.
- `curvelib.offset_crv_both_sides`: offsets are checked *before* their end points are
  used; closed curves return both offsets uncapped; invalid `cap_style` raises.
- `kukalib`: `write_file` keeps the `DEF <name>` line in sync with a truncated file
  name (KRC rejects mismatches); `set_velocity` validates `> 0`; docstrings of
  `ptp`/`lin` corrected.
- `gcodelib`: `load_machine_properties` rejects non-string ids; `GCodeLib`
  guards against a missing bounding box; `calculate_flow` documents the `*10` factor.
- `wasp_delta.py`: header bounds and the delta build-volume check now run on the
  *centred* geometry (they ran on the raw points); dead O(n²) `selfclosestpt2` call
  disabled. **Output header values change — re-run and diff.**
- `adaptive_slicing.py`: missing `import Grasshopper as gh`. `img_projection.py`:
  surface normal was evaluated at image pixel coordinates instead of the surface UV.
  `porous_DC26.py`: `v_reverse`/`v_shift`/`v_scale` defaults restored (were commented
  out but still used). `sampled_freeform_triangles.py`: `layers` is optional as
  documented; `layer_height` must be `> 0`. `filament_mesh.py`: 54 unreachable lines
  removed. `_get_param` in the porous scripts treats an unconnected (None) input as
  missing.

### 2026-11-19 — kukalib critical fixes

Headless-verified against the previous commit: a valid program is byte-identical. Changes only
affect input that used to produce a program the controller rejects.

- `krl_name()`: program and file names are cleaned to a valid KRL name (ASCII letters, digits,
  `_`, no leading digit, at most 24 characters). `write_file` always sets the DEF line to the file
  name it actually writes, keeps the original name as `;FULLNAME:` right after DEF, no longer
  appends to `self.code`, and returns the written path (`kuka.py` prints that path).
- Tool and base numbers must be whole numbers and are written as INT (`6.0` gave `TOOL_NO 6.0`).
- `$VEL.CP` and `WAIT SEC` use plain decimals (`_krl_real`); `str()` gave `5e-05`.
- `set_output`/`wait_for_input` validate the I/O number; `wait` rejects negative times;
  `krl_header` refuses a second call; invalid local subprogram names raise.

Open questions for the maintainer (not changed):

- `kuka.py` ends the main program with a raw `$OUT[3]=FALSE`, which with the inverted
  extruder logic means "extruder running" — confirm whether this is a deliberate
  "release the stop signal" or a leftover.
- `img_projection.py` reads a global `pt` when `srf1` is connected; it must be a
  component input or the script raises `NameError`.
- `ultimaker_speeds.py` centres `toolpath` for the bounds check but emits `PTS`
  untouched; `VEL` is a flow multiplier that assumes 1 mm point spacing.
- `ultimaker.py` emits `M106` on every point above Z=2 (harmless, bloats the file) and
  its `flow` input only lands in the header, unlike `wasp_delta.py`.

### 2026-11-19 — kukalib motions and Rhino conversion

New in `kukalib.py` (existing calls give byte-identical programs; headless-checked against the
previous version, not yet run on a controller):

- Motions: `circ`/`circ_rel` (auxiliary point written as X, Y, Z only, optional `ca`),
  `ptp_pose` (Cartesian PTP with Status/Turn), `ptp_rel`, `lin_rel` rotations and `#TOOL`, a SPLINE
  block (`start_spline` ... `end_spline`; KR C4 / KSS 8.x only, other statements refused inside it),
  and `approx="C_PTP"` on `ptp`. Approximation suffixes are validated per motion type.
- Settings: `set_acceleration` ($ACC.CP), `set_approximation` ($APO.CDIS/CVEL/CORI/CPTP),
  `set_orientation_mode` ($ORI_TYPE/$CIRC_TYPE), `set_ptp_velocity` (same 10 % / 25 % caps as the
  header), `set_ptp_acceleration`. `XYZ_DECIMALS`/`ABC_DECIMALS` set target precision (1 / 2).
- `pose(item, orientation, flip, scale)`: plane axes map to tool axes, so WorldXY = A 0 B 0 C 0
  (what `kuka.py` writes); `flip=True` turns 180 degrees about X (WorldXY -> C 180). Same ZYX
  convention as kr16cell's pendant-verified `xyzabc_from_frame` (checked on 500 random frames).
  `geometrylib.plane_to_abc` is an older, unused variant with ad-hoc angle ranges; prefer `pose`.
- Joint values in `ptp`/`krl_header` that `str()` would write in exponent notation are written as
  plain decimals; every other value is written exactly as before.
- Motion targets must be 6 finite numbers (NaN and bools are refused). Rhino objects go through
  `pose()` first.

A generated program with every new motion passes kr16cell's KRL lint and simulates there
(`kr16cam.load`), with SPL segments drawn as straight lines. Needs a controller check: CIRC with
`CA`, `PTP` with `S`/`T`, `$ORI_TYPE`/`$CIRC_TYPE`, and the SPLINE block with `ENDSPLINE C_SPL`.

### 2026-11-27 — bead footprint tools

New (headless-verified; the Rhino side still needs a GH run):

- `libs/beadlib.py`: Rhino-free footprint of the printed filament (disc sweep of the
  whole toolpath via shapely, replacing two-sided offsets that self-intersect on tight
  curvature). Corner types are registered functions (`@register_corner`), so new ones
  need no change elsewhere. `islands()` returns the regions enclosed by the bead, cut
  where another bead lies inside them. Validation goes through `iolib`.
- `libs/printlib.py`: `bead_footprint(...)` converts curves (GUIDs or geometry) to the
  layer plane, calls `beadlib`, and builds planar Breps with holes, plus island Breps
  when `with_islands=True`. It returns `(surfaces, outlines, areas, islands, options)`.
  The `beadlib` import is local to the function on purpose (see §2.1).
- `scripts/bead_footprint.py`: GH component over `printlib.bead_footprint`, with the
  `# r: shapely>=2.0` requirement line and PEP 8 input names.
- `tests/test_beadlib.py`: 18 tests, passing on Python 3.9 / shapely 2.0.7 and
  Python 3.13 / shapely 2.2. `printlib.bead_footprint` and the script were also run
  against stub Rhino modules (curves, GUIDs, per-curve widths, machine profile width,
  islands with and without the output, errors, off-plane warning).

Needs a manual GH run: `scripts/bead_footprint.py` (Brep creation with holes, island
Breps, plane transforms, the output-name check behind `islands`, first-run shapely
install via `# r:`).

### 2026-11-30 — bead_footprint list inputs

- Bug: `scripts/bead_footprint.py` failed with "curves should be a list or tuple."
  `iolib.require_list` only accepts Python lists/tuples, but a GH input arrives as a
  single object (Item Access) or, with List Access, possibly as a .NET list. The same
  applied to `bead_width`.
- New `iolib.as_list(value)`: None -> [], list/tuple/other non-string iterable ->
  list, single item -> [item]. Use it to normalise GH inputs before `require_list`.
- `printlib.bead_footprint` normalises `curves` and `bead_width` with `as_list`; the
  script does too and warns when `curve` is set to Item Access (the component would
  then run once per curve and never merge beads).
- Numbers and booleans typed in a GH Panel reach an untyped input as text: `"40"`
  failed `validate_scalar` ("must be numeric"), and `bool("False")` is True, so
  `union = "False"` silently merged everything. New `iolib.to_float(name, value)` and
  `iolib.to_bool(name, value)` convert GH input values; the script uses them before
  calling `printlib`, which stays strict. Output change: `union` given as "False"
  text now really returns one footprint per curve.
- Headless-checked against stub Rhino modules (single curve, single width, .NET-like
  list, tuple, empty list, None items, GUID, Panel text for numbers and booleans).
  Needs a GH re-run of the component.

### 2026-12-10 — Duet3D delta exporter

- New `scripts/duet3d_delta.py` and `machine_settings/duet3d_delta.json`, from the legacy
  DeltaGcode_single.py / DeltaGcode_double.py (IronPython GH components, not in the repo).
  Modes `single` / `double` / `mixing`. Mixing: `mixing_value` v per point (or one, or one
  per curve) -> `M567 P<mix_tool> E1:(1-v):v`, written only when the value rounded to
  `mix_step` changes. RRF multiplies E by each ratio (no normalisation, sum 2 here) and
  `G10`/`G11` act on every drive of the tool (docs.duet3d.com G-code dictionary).
  `M568 S1` (mixing on) is obsolete since RRF 1.19, do not emit it.
- Legacy quirks kept per mode in `MODE_DEFAULTS` (flow divisor 10 vs 1, double adds
  `height` to Z, base layers = first 9 curves). Legacy bugs fixed: the `0 > z > 700`
  check never fired (now `gcodelib.is_within_build_volume`); `baselayer` was undefined in
  single mode (crashed on two curves at the same Z); the loop-closing branch
  `index == len(points)` never ran (closed curves now end on their start point);
  layer comments lagged one curve; `M92` ("reset position") removed, it sets steps/mm.
- Headless-checked with stub `rhinoscriptsyntax` (all modes, per-point/per-curve/single
  mixing values, cleaning, out-of-volume report, file save). Needs a GH run and a dry run
  on the printer.

### 2026-12-21 — sampled_freeform_triangles review, overhang/bridge check

- New `libs/supportlib.py` (+ `tests/test_supportlib.py`, 14 tests, plain CPython): port of
  gcode-review's support analysis, same concrete limits (20 deg, bridge 0 mm, unsupported 5 mm;
  the one cementitious corbelling figure found was 17.5 deg, Appl. Sci. 2024 14(17) 7800). Adds the
  overhang as % of the bead width per layer, and an optional `max_overhang_pct` limit. Paths that
  join end to start are one bead; a jump is a travel.
- `printlib.support_filaments`: coloured filament mesh for a report. `srflib.image_color_at`:
  image colour at a normalised UV; `sample_surface_color` now calls it (same pixels).
- `scripts/sampled_freeform_triangles.py`: new optional inputs `material`, `bead_width`,
  `max_bridge`, `max_overhang_pct`, `show_support`; outputs `e` (filaments), `f` (report). The check
  runs on output `a` every solve (warning when past the limits, remark otherwise).
  `max_overhang` is both the support taper and the check limit; unconnected it is the
  material's value (was 0, or an error).
- Fixes (output changes, re-run in GH): openings and supports are carried row to row by
  closest point (the raw/normalised parameter of the source row was reused on other curves);
  unconnected inputs fall back to defaults (were None -> "must be a number"); numbers and
  booleans from Panel text (`bool("False")` was True); div_dist gradient sampled on
  `guide_srf` like every other parameter; image colour read at the same face/UV as the
  gradients; `row_shift` per opening row (was the last sample's value for all rows); points
  spaced by arc length (were by parameter); random-seed spacing by real arc length; preset
  > 15 is an error (was clamped to 14); `num_u` < 1 and x/y/z gradients without `domain` are
  validation errors. Perf: largest Brep face and curve lengths cached, one closest-point search per
  guide sample. Removed unused `add_wall_opening`, `build_closed_output`.
- Headless: supportlib tests, a synthetic concrete wall with a tapered opening (sides 43.9 deg
  as computed by hand), script helpers against stub Rhino modules. Needs a GH run.

### 2026-12-22 — filament mesh colours and thickness per point

- `scripts/filament_mesh.py` is general: `width`/`height` take 1 value (as before) or 1 per
  polyline vertex; new optional `colours` (1 or 1 per vertex) gives vertex colours, caps take
  their end section's colour. With one width/height and no colours the mesh is as before
  (sweep code unchanged; a per-vertex profile is built only when sizes vary). Values sit on
  polyline vertices when the counts agree (a closed polyline may omit the repeated end
  vertex), else are spread evenly along the curve (remark); linear blend between vertices.
  No mixing logic in the mesh script (the earlier `mixing_value`/`colour_0`/`colour_1`
  inputs of PR 5 were removed again).
- New `scripts/filament_points.py`: points + optional per-point `width`, `height`, `colours`
  (each 1 or 1 per point, `iolib.match_count`) -> `curve` (PolylineCurve) and per-vertex
  lists; consecutive repeated points merged with their values.
- New `scripts/mixing_colours.py`: `mixing_value` -> `colours` via `srflib.gradient_colour`
  between `colour_0` (E1) and `colour_1` (E2); clamped to 0..1 with a warning.
- Libs: `iolib.to_colour` (GH/System.Drawing colours, 3/4 numbers 0..255 or 0..1 floats,
  "r,g,b", "#rrggbb"/"#aarrggbb", packed ints, names via System.Drawing inside Rhino) and
  `iolib.match_count`; `srflib.gradient_colour`/`argb_to_color`; `curvelib.polyline_vertex_lengths`/
  `value_positions`; `geometrylib.value_at`. Tests in `tests/test_iolib_inputs.py`.
- Still local, marked PROMOTE TO LIBS (to evaluate): `_opt` (now in 4 scripts incl.
  `duet3d_delta.py`) and `frame_lengths`/`per_section` in `filament_mesh.py`.
- Headless-checked with stub Rhino modules (unchanged mesh, per-vertex width/height/colours,
  count mismatch, converter chain, duplicates, errors). Needs a GH run: vertex colours after
  `Mesh.Append`/`Compact`, colour inputs as GH colours, varying sections on real curves.

### 2026-12-22 — bridge sagging simulation

- New `libs/saglib.py` (+ `tests/test_saglib.py`, 16 tests) and `scripts/bridge_sag.py`: closed-form
  catenaries per hanging bead, bottom to top, each layer over the already sagged ones. One material
  value, `hang_length` (longest fresh filament that hangs from the nozzle), in
  `supportlib.MATERIAL_PROFILES`. The defaults are placeholders: concrete/clay from an assumed
  1 kPa yield stress, plastics so that `max_bridge` sags one 0.2 mm layer.
- `supportlib`: the "nearest bead below" search is now `BeadIndex`, path flattening `layer_paths`.
  `analyze_support` gives the same reports as before (compared on 150 random toolpaths).
- `printlib.filament_boxes` is the mesh builder taken out of `support_filaments` (same mesh on
  level layers; boxes on sloping segments are now square to the bead).
- `iolib.optional_input(globals(), name, default)` is the shared version of the local `_opt`;
  `duet3d_delta.py`, `filament_mesh.py`, `filament_points.py` and `mixing_colours.py` still have
  their own copy. `_branches` (tree input to lists) in `bridge_sag.py` is marked PROMOTE TO LIBS.
- Checked with stub Rhino modules only. Needs a GH run: tree input, curves, mesh, speed.
