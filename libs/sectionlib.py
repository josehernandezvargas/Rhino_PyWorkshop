# libs/sectionlib.py
"""2D thermal sections of printed walls: toolpaths -> bead footprint -> 1 m cut -> THERM.

Rhino-free (shapely, beadlib, iolib; fairyfly-therm only when writing .thmz),
so the same code runs inside a Grasshopper Python 3 component and from the
command line (scripts/thermal_section.py).

Pipeline for one layer of one wall variant:

    toolpaths (x, y, z)          from GH (thermal_patterns.py) or a job file
      -> wall frame              x along the wall, y across it (exterior side -y by default)
      -> bead footprint          beadlib.footprint, disc sweep of every path
      -> cavities                beadlib.islands, regions enclosed by the bead
      -> window cut              window_length (1000 mm) along the wall, centred
                                 unless window_start is given
      -> boundaries              domain outline split at the two cut lines into an
                                 exterior and an interior chain; the cut edges get no
                                 boundary, so THERM treats them as adiabatic
      -> exports                 .thmz (fairyfly-therm), .svg preview, metrics row

Exchange format (job file, one JSON file per wall variant), written by the GH
component when Rhino is needed to build the toolpaths, read by the batch CLI:

    {
      "schema": "rhino_pyworkshop.wall_toolpaths/1",
      "id": "A_amp50_cl30",
      "params": {...},              # generator parameters, copied to summary.csv
      "settings": {...},            # section settings used in GH (optional)
      "frame": {"origin": [x, y], "x_axis": [ux, uy]} or null,
      "layers": [{"index": 0, "z": 0.0,
                  "paths": [{"points": [[x, y], ...], "closed": false}, ...]}]
    }
"""
import csv
import json
import math
import os
import shutil
import tempfile

import iolib as io

try:
    import shapely
    from shapely.geometry import LineString, Polygon, box
    from shapely.ops import unary_union
except ImportError as _exc:  # pragma: no cover - depends on the Rhino install
    raise ImportError(
        "sectionlib needs shapely >= 2.0. In a Rhino 8 Script component add "
        "'# r: shapely>=2.0' to the script; in plain Python run 'pip install shapely'."
    ) from _exc

import beadlib as bl


SCHEMA = "rhino_pyworkshop.wall_toolpaths/1"

# ---------------------------------------------------------------------------
# Settings
# ---------------------------------------------------------------------------

#: Defaults for every setting. Material and boundary values are placeholders:
#: set them to your measured / standard values (settings file or GH inputs).
DEFAULTS = {
    # which layers of a variant to section: "all" or a list of layer indices
    "layers": [0],
    # bead footprint (beadlib.BeadOptions names)
    "bead_width": 20.0,
    "corner_style": "round",
    "end_cap": "round",
    "corner_blend": 20.0,
    "corner_bulge": 0.25,
    "corner_mitre": 2.0,
    "fuse_gap": 1.0,
    "tolerance": 0.25,
    # window cut
    "window_length": 1000.0,
    "window_start": None,          # None: window centred on the wall
    "exterior_side": "-y",         # side of the wall frame facing outside: "-y" | "+y"
    "min_cavity_area": 25.0,       # mm2; smaller enclosed voids are filled with concrete
    # materials (PLACEHOLDER values)
    "cavity_fill": "foam",         # "foam" (solid fill) | "air" (THERM frame cavity)
    "k_printed": 1.60,             # W/mK
    "rho_printed": 2200.0,         # kg/m3
    "k_fill": 0.10,                # W/mK, used when cavity_fill = "foam"
    "rho_fill": 400.0,             # kg/m3
    "printed_name": "3DCP printed concrete",
    "fill_name": "Foam concrete fill",
    # boundary conditions (ISO 6946 style: Rse = 0.04, Rsi = 0.13)
    "t_ext": 0.0,
    "h_ext": 25.0,
    "t_int": 20.0,
    "h_int": 7.69,
    "u_factor_tag": "Wall",
}

_BEAD_KEYS = ("bead_width", "corner_style", "end_cap", "corner_blend", "corner_bulge",
              "corner_mitre", "fuse_gap", "tolerance")


def resolve_settings(*layers):
    """Merge settings dicts over DEFAULTS (later wins). None values and None
    dicts are skipped, unknown keys raise, so a typo cannot be ignored silently."""
    out = dict(DEFAULTS)
    for layer in layers:
        if not layer:
            continue
        for key, value in dict(layer).items():
            if key.startswith("_"):
                continue  # comments in settings files ("_note": ...)
            if key not in DEFAULTS:
                raise io.ValidationError("Unknown section setting '{}'. Known: {}.".format(
                    key, ", ".join(sorted(DEFAULTS))))
            if value is not None or key == "window_start":
                out[key] = value
    _validate_settings(out)
    return out


def _validate_settings(s):
    for key in ("bead_width", "tolerance", "window_length", "k_printed", "rho_printed",
                "k_fill", "rho_fill", "h_ext", "h_int"):
        s[key] = io.validate_scalar(key, s[key], min_value=0, allow_zero=False)
    for key in ("corner_blend", "corner_bulge", "fuse_gap", "min_cavity_area"):
        s[key] = io.validate_scalar(key, s[key], min_value=0)
    s["corner_mitre"] = io.validate_scalar("corner_mitre", s["corner_mitre"], min_value=1.0)
    for key in ("t_ext", "t_int"):
        s[key] = io.validate_scalar(key, s[key])
    if s["window_start"] is not None:
        s["window_start"] = io.validate_scalar("window_start", s["window_start"])
    if s["exterior_side"] not in ("-y", "+y"):
        raise io.ValidationError("exterior_side must be '-y' or '+y'.")
    if s["cavity_fill"] not in ("foam", "air"):
        raise io.ValidationError("cavity_fill must be 'foam' or 'air'.")
    if s["layers"] != "all":
        s["layers"] = [int(i) for i in io.as_list(s["layers"])]
    s["corner_style"] = str(s["corner_style"]).strip().lower()
    s["end_cap"] = str(s["end_cap"]).strip().lower()


def load_settings(path):
    """Settings dict from a JSON file (keys as in DEFAULTS; "_..." keys are comments)."""
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise io.ValidationError("Settings file {} must contain a JSON object.".format(path))
    return data


def write_settings_template(path):
    """Write DEFAULTS as an editable settings file."""
    data = {"_note": "Section settings for sectionlib / scripts/thermal_section.py. "
                     "Material and boundary values are placeholders: replace them."}
    data.update(DEFAULTS)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    return path


# ---------------------------------------------------------------------------
# Job files (toolpath exchange between GH and the batch CLI)
# ---------------------------------------------------------------------------

def group_layers(paths, z_tol=1.0):
    """Group (points_xyz, closed) paths into layers by their z.

    Returns [{"index", "z", "paths": [{"points": [[x, y], ...], "closed"}]}],
    sorted by z. Points without z count as z = 0.
    """
    items = []
    for pts, closed in paths:
        pts = [tuple(float(c) for c in p) for p in pts]
        if len(pts) < 2:
            continue
        z = sum(p[2] if len(p) > 2 else 0.0 for p in pts) / len(pts)
        items.append((z, [[p[0], p[1]] for p in pts], bool(closed)))
    items.sort(key=lambda t: t[0])
    layers = []
    for z, pts, closed in items:
        if layers and abs(z - layers[-1]["z"]) <= z_tol:
            layers[-1]["paths"].append({"points": pts, "closed": closed})
        else:
            layers.append({"index": len(layers), "z": round(z, 6),
                           "paths": [{"points": pts, "closed": closed}]})
    return layers


def make_variant(variant_id, layers, params=None, settings=None, frame=None, source=None):
    """A job-file dict for one wall variant (see module docstring)."""
    if not str(variant_id).strip():
        raise io.ValidationError("variant_id must not be empty.")
    return {"schema": SCHEMA, "id": str(variant_id).strip(), "params": dict(params or {}),
            "settings": dict(settings or {}), "frame": frame, "source": source,
            "layers": layers}


def safe_name(text):
    """File-system safe version of a variant id."""
    keep = "".join(c if (c.isalnum() or c in "-_.") else "_" for c in str(text))
    return keep.strip("._") or "variant"


def save_variant(variant, folder):
    """Write a variant to <folder>/<id>.json and return the path."""
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, safe_name(variant["id"]) + ".json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(variant, f, indent=1)
    return path


def load_variants(inputs):
    """Variants from job files and/or folders of job files (sorted by file name)."""
    files = []
    for item in io.as_list(inputs):
        if os.path.isdir(item):
            files += sorted(os.path.join(item, n) for n in os.listdir(item) if n.lower().endswith(".json"))
        else:
            files.append(item)
    variants = []
    for path in files:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        if data.get("schema") != SCHEMA:
            raise io.ValidationError("{} is not a wall toolpath job file (schema {!r}).".format(
                path, data.get("schema")))
        data["_file"] = path
        variants.append(data)
    return variants


def parse_params(text):
    """Variant parameters from GH text: JSON ('{"amp": 50}') or 'amp=50; cl=30'."""
    if text is None:
        return {}
    if isinstance(text, dict):
        return dict(text)
    items = [str(t) for t in io.as_list(text)]
    joined = ";".join(items).strip()
    if not joined:
        return {}
    if joined.startswith("{"):
        return json.loads(joined)
    out = {}
    for part in joined.replace("\n", ";").split(";"):
        if not part.strip():
            continue
        if "=" not in part:
            raise io.ValidationError("variant_params: expected key=value, got {!r}.".format(part))
        key, value = part.split("=", 1)
        value = value.strip()
        try:
            value = float(value) if any(c in value for c in ".eE") else int(value)
        except ValueError:
            pass
        out[key.strip()] = value
    return out


# ---------------------------------------------------------------------------
# Wall frame
# ---------------------------------------------------------------------------

class Frame:
    """2D frame: x along the wall, y across it (y = x rotated +90 degrees)."""

    def __init__(self, origin, x_axis):
        ux, uy = float(x_axis[0]), float(x_axis[1])
        n = math.hypot(ux, uy)
        if n == 0:
            raise io.ValidationError("Wall frame axis has zero length.")
        self.origin = (float(origin[0]), float(origin[1]))
        self.ux = (ux / n, uy / n)
        self.uy = (-self.ux[1], self.ux[0])

    def to_local(self, p):
        dx, dy = p[0] - self.origin[0], p[1] - self.origin[1]
        return (dx * self.ux[0] + dy * self.ux[1], dx * self.uy[0] + dy * self.uy[1])

    def to_world(self, p):
        return (self.origin[0] + p[0] * self.ux[0] + p[1] * self.uy[0],
                self.origin[1] + p[0] * self.ux[1] + p[1] * self.uy[1])

    def as_dict(self):
        return {"origin": list(self.origin), "x_axis": list(self.ux)}

    @classmethod
    def from_dict(cls, d):
        return cls(d["origin"], d["x_axis"]) if d else None

    @classmethod
    def from_line(cls, start, end):
        """Frame from the wall's base line (e.g. thermal_patterns' input_crv):
        x from start to end, so its right-hand side is -y."""
        return cls(start, (end[0] - start[0], end[1] - start[1]))

    @classmethod
    def from_points(cls, pts):
        """Principal axis of the points. The direction sign is ambiguous, so x
        is chosen to point towards +X (or +Y if the wall is parallel to Y):
        check exterior_side when no base line is given."""
        n = len(pts)
        if n < 2:
            raise io.ValidationError("Need at least two points for a wall frame.")
        mx = sum(p[0] for p in pts) / n
        my = sum(p[1] for p in pts) / n
        sxx = sum((p[0] - mx) ** 2 for p in pts)
        syy = sum((p[1] - my) ** 2 for p in pts)
        sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
        ang = 0.5 * math.atan2(2 * sxy, sxx - syy)
        ux, uy = math.cos(ang), math.sin(ang)
        if ux < -1e-9 or (abs(ux) <= 1e-9 and uy < 0):
            ux, uy = -ux, -uy
        return cls((mx, my), (ux, uy))


# ---------------------------------------------------------------------------
# Section
# ---------------------------------------------------------------------------

class Section:
    """A cut 2D section in section coordinates (mm): x from 0 to window_length
    along the wall, y from 0 (exterior face) across the wall."""

    def __init__(self, concrete, cavities, exterior, interior, window, frame, shift,
                 flip, z, metrics, name=""):
        self.concrete = concrete    # list of Polygons (printed concrete)
        self.cavities = cavities    # list of Polygons (enclosed cavities)
        self.exterior = exterior    # list of polylines [(x, y), ...] (exterior boundary)
        self.interior = interior    # list of polylines (interior boundary)
        self.window = window        # (x0, x1) in the wall frame
        self.frame = frame
        self.shift = shift          # (dx, dy): section coords = wall-frame coords - shift (after flip)
        self.flip = flip            # True when exterior_side is "+y" (y mirrored)
        self.z = z
        self.metrics = metrics
        self.name = name

    # -- coordinates -------------------------------------------------------
    def to_world(self, p):
        """Section (x, y) -> world (X, Y). Z is self.z."""
        x, y = p[0] + self.shift[0], p[1] + self.shift[1]
        if self.flip:
            y = -y
        return self.frame.to_world((x, y))

    def world_rings(self, kind):
        """[(outer, holes)] in world XY for kind 'concrete' or 'cavities'."""
        out = []
        for poly in getattr(self, kind):
            outer, holes = bl.rings(poly)
            out.append(([self.to_world(p) for p in outer],
                        [[self.to_world(p) for p in h] for h in holes]))
        return out

    def world_polylines(self, kind):
        """World XY polylines for kind 'exterior', 'interior' or 'window'."""
        if kind == "window":
            length = self.window[1] - self.window[0]
            ymax = self.metrics["wall_thickness_mm"]
            corners = [(0, 0), (length, 0), (length, ymax), (0, ymax), (0, 0)]
            return [[self.to_world(p) for p in corners]]
        return [[self.to_world(p) for p in line] for line in getattr(self, kind)]


def build_section(layer_paths, settings, frame=None, name=""):
    """Section for one layer.

    layer_paths  list of {"points": [[x, y], ...], "closed": bool} or
                 (points, closed) in world XY (one layer).
    settings     dict from resolve_settings().
    frame        Frame; None -> principal axis of the points (Frame.from_points).
    """
    s = settings
    paths = []
    for p in layer_paths:
        pts, closed = (p["points"], p.get("closed", False)) if isinstance(p, dict) else (p[0], p[1])
        paths.append(([(float(q[0]), float(q[1])) for q in pts], bool(closed)))
    if not paths:
        raise io.ValidationError("build_section: the layer has no toolpaths.")
    if frame is None:
        frame = Frame.from_points([q for pts, _ in paths for q in pts])
    flip = s["exterior_side"] == "+y"

    local = []
    for pts, closed in paths:
        loc = [frame.to_local(q) for q in pts]
        if flip:
            loc = [(x, -y) for x, y in loc]
        local.append((loc, closed))

    opt = bl.BeadOptions(**{k: s[k] for k in _BEAD_KEYS}, union=True)
    polys = bl.footprint(local, opt)[0]
    if not polys:
        raise io.ValidationError("build_section: empty bead footprint.")
    islands = bl.islands(polys)
    small = [i for i in islands if i.area < s["min_cavity_area"]]
    islands = [i for i in islands if i.area >= s["min_cavity_area"]]
    concrete_all = unary_union(polys + small)

    # window along the wall
    minx, miny, maxx, maxy = concrete_all.bounds
    length = s["window_length"]
    if s["window_start"] is None:
        x0 = 0.5 * (minx + maxx) - 0.5 * length
    else:
        x0 = s["window_start"]
    x1 = x0 + length
    if x0 < minx - 1e-6 or x1 > maxx + 1e-6:
        raise io.ValidationError(
            "build_section: the {:.0f} mm window [{:.1f}, {:.1f}] does not fit in the wall "
            "[{:.1f}, {:.1f}] (wall frame x).".format(length, x0, x1, minx, maxx))
    pad = (maxy - miny) + 10.0
    cut = box(x0, miny - pad, x1, maxy + pad)

    grid = 1e-3
    concrete_c = shapely.set_precision(concrete_all.intersection(cut), grid)
    cavity_c = shapely.set_precision(unary_union(islands).intersection(cut), grid) if islands else None
    domain = unary_union([concrete_c] + ([cavity_c] if cavity_c is not None else []))
    domain_polys = bl.polygons(domain)
    if len(domain_polys) != 1:
        raise io.ValidationError(
            "build_section: the section is not one connected region inside the window "
            "({} parts). Check that the pattern connects the wall faces.".format(len(domain_polys)))
    domain = domain_polys[0]
    if domain.interiors:
        # voids not classified as cavities (e.g. under min_cavity_area after cutting)
        domain = Polygon(domain.exterior)
    # cavities and concrete re-derived from the same domain so shared edges coincide
    tiny = 0.5 * s["min_cavity_area"]
    cavities = [c for c in bl.polygons(domain.difference(concrete_c)) if c.area >= tiny]
    concrete = bl.polygons(domain.difference(unary_union(cavities))) if cavities else [domain]

    metrics = _metrics(concrete, cavities, domain, x0, length, s)

    # THERM shapes must not have holes: cut every shape with vertical lines
    # through the holes (same lines for concrete and cavities, so vertices match)
    concrete, cavities = _split_holes(concrete, cavities, miny - pad, maxy + pad, grid)

    ext_chain, int_chain = _split_boundary(domain, x0, x1)

    # section coordinates: x from 0 at the window start, y from 0 at the exterior face
    dmin_y = domain.bounds[1]
    shift = (x0, dmin_y)

    concrete = [_translate(p, -shift[0], -shift[1]) for p in concrete]
    cavities = [_translate(p, -shift[0], -shift[1]) for p in cavities]
    ext_chain = [(x - shift[0], y - shift[1]) for x, y in ext_chain]
    int_chain = [(x - shift[0], y - shift[1]) for x, y in int_chain]
    return Section(concrete, cavities, [ext_chain], [int_chain], (x0, x1), frame, shift, flip,
                   None, metrics, name)


def _split_holes(concrete, cavities, y0, y1, grid):
    """Split polygons with holes into hole-free pieces by vertical lines through
    a point inside each hole. All shapes are cut by the same lines so that the
    pieces of neighbouring shapes share their new vertices."""
    xs = sorted({round(Polygon(h).representative_point().x, 6)
                 for poly in concrete + cavities for h in poly.interiors})
    if not xs:
        return concrete, cavities
    from shapely.ops import split
    # one line at a time: shapely 2.0 (Rhino 8) cannot split a polygon by a MultiLineString
    blades = [LineString([(x, y0), (x, y1)]) for x in xs]

    def cut(polys):
        for blade in blades:
            nxt = []
            for poly in polys:
                pieces = list(split(poly, blade).geoms) if poly.intersects(blade) else [poly]
                for piece in pieces:
                    nxt += [q for q in bl.polygons(shapely.set_precision(piece, grid)) if q.area > 1e-6]
            polys = nxt
        return polys

    concrete, cavities = cut(concrete), cut(cavities)
    if any(p.interiors for p in concrete + cavities):  # pragma: no cover - defensive
        raise io.ValidationError("build_section: could not remove all holes from the shapes.")
    return concrete, cavities


def _translate(geom, dx, dy):
    from shapely import affinity
    return affinity.translate(geom, dx, dy)


def _split_boundary(domain, x0, x1, tol=1e-3):
    """Split the domain outline at the two cut lines into (exterior, interior)
    chains of points. The exterior chain is the one with the smaller y."""
    ring = list(domain.exterior.coords)[:-1]
    n = len(ring)
    on_cut = []
    for i in range(n):
        a, b = ring[i], ring[(i + 1) % n]
        on_cut.append((abs(a[0] - x0) < tol and abs(b[0] - x0) < tol) or
                      (abs(a[0] - x1) < tol and abs(b[0] - x1) < tol))
    if not any(on_cut):
        raise io.ValidationError("build_section: the domain does not reach the cut lines.")
    # start right after a cut edge, collect runs of non-cut edges
    start = next(i for i in range(n) if on_cut[i] and not on_cut[(i + 1) % n])
    chains, current = [], None
    for k in range(1, n + 1):
        i = (start + k) % n
        if on_cut[i]:
            if current:
                chains.append(current)
                current = None
            continue
        if current is None:
            current = [ring[i]]
        current.append(ring[(i + 1) % n])
    if current:
        chains.append(current)
    if len(chains) != 2:
        raise io.ValidationError(
            "build_section: a cut line of the window crosses a void that is not enclosed by the bead "
            "(the outline touches the cut lines {} times instead of 2). Usually the window is too "
            "close to a wall end: move it with window_start or shorten window_length.".format(len(chains)))
    chains.sort(key=lambda c: sum(p[1] for p in c) / len(c))
    return chains[0], chains[1]


def _metrics(concrete, cavities, domain, x0, length, s):
    a_conc = sum(p.area for p in concrete)
    a_cav = sum(p.area for p in cavities)
    miny, maxy = domain.bounds[1], domain.bounds[3]
    ymid = 0.5 * (miny + maxy)
    mid = LineString([(x0, ymid), (x0 + length, ymid)]).intersection(unary_union(concrete))
    segs = [g for g in getattr(mid, "geoms", [mid]) if not g.is_empty and g.length > 0]
    return {
        "window_length_mm": round(length, 3),
        "wall_thickness_mm": round(maxy - miny, 3),
        "concrete_area_mm2": round(a_conc, 2),
        "cavity_area_mm2": round(a_cav, 2),
        "concrete_fraction": round(a_conc / (a_conc + a_cav), 4) if a_conc + a_cav else 0.0,
        "printed_mass_kg_m2": round(a_conc / length * s["rho_printed"] / 1000.0, 3),
        "n_cavities": len(cavities),
        "n_mid_bridges": len(segs),
        "bridge_width_per_m_mm": round(sum(g.length for g in segs) / length * 1000.0, 2),
        "cavity_fill": s["cavity_fill"],
    }


# ---------------------------------------------------------------------------
# Exports
# ---------------------------------------------------------------------------

def section_model(section, settings, name=None):
    """fairyfly Model of the section (needs fairyfly-therm)."""
    try:
        from ladybug_geometry.geometry3d import Face3D, LineSegment3D, Point3D
        from fairyfly.boundary import Boundary
        from fairyfly.model import Model
        from fairyfly.shape import Shape
        from fairyfly_therm.condition.steadystate import SteadyState
        from fairyfly_therm.lib.materials import air_cavity
        from fairyfly_therm.material.solid import SolidMaterial
    except ImportError as exc:
        raise ImportError("Writing .thmz needs fairyfly-therm: 'pip install fairyfly-therm' "
                          "(in a Rhino 8 Script component: '# r: fairyfly-therm').") from exc
    s = settings
    printed = SolidMaterial(s["k_printed"], density=s["rho_printed"])
    printed.display_name = s["printed_name"]
    if s["cavity_fill"] == "foam":
        fill = SolidMaterial(s["k_fill"], density=s["rho_fill"])
        fill.display_name = s["fill_name"]
    else:
        fill = air_cavity
    ext = SteadyState(s["t_ext"], s["h_ext"])
    ext.display_name = "Exterior"
    inn = SteadyState(s["t_int"], s["h_int"])
    inn.display_name = "Interior"

    def face(poly):
        outer, holes = bl.rings(poly)
        return Face3D([Point3D(x, y, 0) for x, y in outer],
                      holes=[[Point3D(x, y, 0) for x, y in h] for h in holes] or None)

    shapes = []
    for i, poly in enumerate(section.concrete):
        sh = Shape(face(poly))
        sh.display_name = "printed_{}".format(i)
        sh.properties.therm.material = printed
        shapes.append(sh)
    for i, poly in enumerate(section.cavities):
        sh = Shape(face(poly))
        sh.display_name = "cavity_{}".format(i)
        sh.properties.therm.material = fill
        shapes.append(sh)

    def segments(lines):
        return [LineSegment3D.from_end_points(Point3D(a[0], a[1], 0), Point3D(b[0], b[1], 0))
                for line in lines for a, b in zip(line[:-1], line[1:])]

    b_ext = Boundary(segments(section.exterior))
    b_ext.display_name = "Exterior"
    b_ext.properties.therm.condition = ext
    b_int = Boundary(segments(section.interior))
    b_int.display_name = "Interior"
    b_int.properties.therm.condition = inn
    b_int.properties.therm.u_factor_tag = s["u_factor_tag"]

    model = Model(shapes, [b_ext, b_int], units="Millimeters")
    model.display_name = name or section.name or "section"
    return model


def write_thmz(section, path, settings, name=None):
    """Write a THERM 8 .thmz file. fairyfly-therm stages its XML files in the
    system temp folder, so each export gets its own temp dir (parallel-safe)."""
    model = section_model(section, settings, name)
    folder = os.path.dirname(os.path.abspath(path))
    os.makedirs(folder, exist_ok=True)
    own = tempfile.mkdtemp(prefix="sectionlib_")
    old = tempfile.tempdir
    tempfile.tempdir = own
    try:
        model.to_thmz(path)
    finally:
        tempfile.tempdir = old
        shutil.rmtree(own, ignore_errors=True)
    return path


def write_svg(section, path, scale=1.0):
    """Quick-look SVG of the section: concrete grey, cavities beige,
    exterior boundary blue, interior boundary red."""
    length = section.window[1] - section.window[0]
    height = section.metrics["wall_thickness_mm"]
    m = 10.0
    w, h = length * scale + 2 * m, height * scale + 2 * m + 18

    def xy(p):
        return "{:.2f},{:.2f}".format(p[0] * scale + m, (height - p[1]) * scale + m + 18)

    def path_d(poly):
        rings = [poly.exterior] + list(poly.interiors)
        return " ".join("M" + " L".join(xy(p) for p in r.coords) + " Z" for r in rings)

    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="{:.0f}" height="{:.0f}" '
           'font-family="sans-serif" font-size="12">'.format(w, h),
           '<text x="{}" y="13">{} | concrete {:.0f} mm2, {} cavities, {:.1f} kg/m2</text>'.format(
               m, section.name, section.metrics["concrete_area_mm2"],
               section.metrics["n_cavities"], section.metrics["printed_mass_kg_m2"])]
    for poly in section.cavities:
        out.append('<path d="{}" fill="#ead9a6" stroke="#8a7a4a" stroke-width="0.4"/>'.format(path_d(poly)))
    for poly in section.concrete:
        out.append('<path d="{}" fill="#9a9a9a" fill-rule="evenodd" stroke="#333" '
                   'stroke-width="0.4"/>'.format(path_d(poly)))
    for lines, color in ((section.exterior, "#1f5fbf"), (section.interior, "#c0392b")):
        for line in lines:
            out.append('<polyline points="{}" fill="none" stroke="{}" stroke-width="1.6"/>'.format(
                " ".join(xy(p) for p in line), color))
    out.append("</svg>")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))
    return path


# ---------------------------------------------------------------------------
# Batch processing
# ---------------------------------------------------------------------------

def selected_layers(variant, settings):
    layers = variant["layers"]
    if settings["layers"] == "all":
        return layers
    by_index = {layer["index"]: layer for layer in layers}
    missing = [i for i in settings["layers"] if i not in by_index]
    if missing:
        raise io.ValidationError("Variant {} has no layer(s) {} (has {}).".format(
            variant["id"], missing, sorted(by_index)))
    return [by_index[i] for i in settings["layers"]]


def section_name(variant_id, layer_index):
    return "{}_L{:02d}".format(safe_name(variant_id), int(layer_index))


def process_variant(variant, out_dir, config=None, overrides=None, write=True, simulate=False):
    """Sections of the selected layers of one variant. Settings precedence:
    DEFAULTS < variant["settings"] < config < overrides. Returns metric rows."""
    settings = resolve_settings(variant.get("settings"), config, overrides)
    frame = Frame.from_dict(variant.get("frame"))
    rows = []
    for layer in selected_layers(variant, settings):
        name = section_name(variant["id"], layer["index"])
        sec = build_section(layer["paths"], settings, frame, name)
        sec.z = layer.get("z")
        row = {"id": name, "variant": variant["id"], "layer": layer["index"], "z": layer.get("z")}
        row.update(sec.metrics)
        if write:
            row["thmz"] = write_thmz(sec, os.path.join(out_dir, name + ".thmz"), settings, name)
            write_svg(sec, os.path.join(out_dir, name + ".svg"))
            if simulate:  # Windows with THERM 8.1 and its redistributable libraries
                from fairyfly_therm.run import run_thmz
                run_thmz(row["thmz"])
                row["simulated"] = True
        row.update({"p_" + k: v for k, v in variant.get("params", {}).items()})
        rows.append(row)
    return rows


def _worker(args):
    variant, out_dir, config, overrides, simulate = args
    try:
        return process_variant(variant, out_dir, config, overrides, True, simulate), None
    except Exception as exc:  # keep the batch running, report at the end
        return [], "{}: {}".format(variant.get("id"), exc)


def run_batch(inputs, out_dir, config=None, overrides=None, workers=1, simulate=False):
    """Process job files / folders; writes .thmz, .svg, summary.csv and
    errors.log (if any) to out_dir. Returns (rows, errors)."""
    variants = load_variants(inputs)
    if not variants:
        raise io.ValidationError("No job files found in {}.".format(inputs))
    os.makedirs(out_dir, exist_ok=True)
    jobs = [(v, out_dir, config, overrides, simulate) for v in variants]
    if workers > 1:
        from concurrent.futures import ProcessPoolExecutor
        with ProcessPoolExecutor(max_workers=workers) as ex:
            results = list(ex.map(_worker, jobs))
    else:
        results = [_worker(j) for j in jobs]
    rows = [r for res, _ in results for r in res]
    errors = [e for _, e in results if e]
    if rows:
        keys = []
        for r in rows:
            keys += [k for k in r if k not in keys]
        keys = [k for k in keys if not k.startswith("p_")] + [k for k in keys if k.startswith("p_")]
        with open(os.path.join(out_dir, "summary.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(sorted(rows, key=lambda r: r["id"]))
    if errors:
        with open(os.path.join(out_dir, "errors.log"), "w", encoding="utf-8") as f:
            f.write("\n".join(errors) + "\n")
    return rows, errors


# ---------------------------------------------------------------------------
# Synthetic demo variants (no Rhino)
# ---------------------------------------------------------------------------

def demo_variants(wall_length=3000.0, nozzle=20.0):
    """Straight-wall toolpaths that approximate thermal_patterns.py patterns A
    (truss with contact lengths) and D (sine), with its external indented
    layer E, for testing the pipeline and producing sample .thmz files without
    Rhino. Not a substitute for GH-exported toolpaths.

    Wall frame: base line along +X from (0, 0); exterior on the -Y side.
    """
    variants = []
    combos = [("A", 50.0, 150.0, 30.0, True), ("A", 50.0, 150.0, 30.0, False),
              ("D", 50.0, 150.0, 0.0, True), ("A", 35.0, 100.0, 20.0, True)]
    for pattern, amp, target_dist, contact, contour in combos:
        ext_amp = 60.0
        layers = []
        for index, factor in enumerate((1.0, -1.0)):
            z = index * 10.0
            paths = [_demo_ext_layer(wall_length, nozzle, ext_amp, target_dist)]
            y0 = amp + nozzle                           # inner pattern base line
            if pattern == "A":
                pts = _demo_truss(wall_length, target_dist, amp * factor, contact, y0)
            else:
                pts = _demo_sine(wall_length, target_dist, amp * factor, y0)
            paths.append({"points": pts, "closed": False})
            if contour:  # interior skin (contour offset nozzle/2 beyond the pattern)
                yi = y0 + amp + nozzle / 2.0
                paths.append({"points": [[0.0, yi], [wall_length, yi]], "closed": False})
            layers.append({"index": index, "z": z, "paths": paths})
        vid = "{}_amp{:.0f}_td{:.0f}_cl{:.0f}{}".format(pattern, amp, target_dist, contact,
                                                       "_contour" if contour else "")
        params = {"pattern": pattern, "amplitude": amp, "target_dist": target_dist,
                  "contact_length": contact, "ext_amplitude": ext_amp, "draw_contour": contour,
                  "synthetic": True}
        variants.append(make_variant(vid, layers, params, frame={"origin": [0, 0], "x_axis": [1, 0]},
                                     source="sectionlib.demo_variants"))
    return variants


def _demo_ext_layer(length, nozzle, ext_amp, target_dist):
    """External layer E: closed loop between y = nozzle/2 and y = nozzle/2 - ext_amp,
    with indents from the inner line towards the exterior at every other module."""
    yi, ye = nozzle / 2.0, nozzle / 2.0 - ext_amp
    n = int(length // target_dist // 2) * 2
    step = length / n
    depth = ext_amp - nozzle / 2.0
    pts = [[0.0, yi]]
    for k in range(1, n, 2):
        x = k * step
        pts += [[x - 10.0, yi], [x - 10.0, yi - depth], [x + 10.0, yi - depth], [x + 10.0, yi]]
    pts += [[length, yi], [length, ye], [0.0, ye]]
    return {"points": pts, "closed": True}


def _demo_truss(length, target_dist, amp, contact, y0):
    n = int(length // target_dist // 2) * 2
    step = length / n
    pts = []
    for i in range(n + 1):
        y = y0 - amp if i % 2 == 0 else y0 + amp
        x = i * step
        for dx in ((-contact / 2.0, contact / 2.0) if contact > 0 else (0.0,)):
            xx = min(max(x + dx, 0.0), length)
            if not pts or abs(pts[-1][0] - xx) > 1e-9 or abs(pts[-1][1] - y) > 1e-9:
                pts.append([xx, y])
    return pts


def _demo_sine(length, target_dist, amp, y0, samples=400):
    n = int(length // target_dist // 2) * 2
    period = 2.0 * length / n
    return [[length * i / samples,
             y0 - amp * math.cos(2.0 * math.pi * (length * i / samples) / period)]
            for i in range(samples + 1)]
