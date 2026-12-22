#! python3
"""Simplified sagging of filament over unsupported areas (bridges, loose ends).

Takes the same layered toolpaths as supportlib and returns where each bead would
end up under its own weight. No FEM: closed-form catenaries, layer by layer.

One material value drives everything, the hang length (mm): the longest piece of
fresh filament that can hang from the nozzle before it tears under its own weight
(tensile strength / specific weight). Measure it by extruding straight down and
measuring the piece that falls off.

- Bridge: the bead takes the catenary whose highest tension just reaches the
  material's strength, sag ~ span^2 / (8 * hang length) for short spans. Past
  1.33 * hang length no catenary holds and the bead is reported as broken (it is
  still drawn, in the deepest shape that could hold), unless it lands on something first.
- Curved bead in the air: its extra length hangs too, and the bead swings
  towards the straight line between its anchors.
- Loose end: carries itself for sqrt(hang length * bead height / 2), then folds
  down and lies along its path once it touches something.
- A bead with no anchor at all drops onto whatever is below.
- Beads above a sagged one hang in their own catenary or rest on it, whichever
  is higher, so the sag fades out over the next layers.
- A bridge that stretches gets narrower (same volume, same height).

A bead is in the air where supportlib says so (a bead width or more from the
bead below); its span is then measured from where the centreline leaves the
material below. Gaps up to about one bead width are carried by the bead itself.
Not modelled: bending stiffness (short spans sag less in reality), print speed,
cooling, setting over time, and steep overhangs that still touch the bead below.

Pure Python (iolib, supportlib), no Rhino: tested headless in
tests/test_saglib.py. The Rhino side is printlib.filament_boxes and
scripts/bridge_sag.py.
"""

import math

import iolib as io
import supportlib as sl

# Half span / catenary parameter at the longest span that holds: u * tanh(u) = 1.
_U_LIMIT = 1.1996786402577338
# Longest span / hang length.
SPAN_LIMIT = 2.0 * _U_LIMIT / math.cosh(_U_LIMIT)
# A bead below that dropped by less than this share of the bead height still carries.
CONTACT_SHARE = 0.1
# Paths that join within this share of the bead width are one bead (as in supportlib).
JOIN_SHARE = 0.25
# Anchors closer than this share of the bead's length: it hangs as a loop.
_LOOP_CHORD = 0.02

BRIDGE, CURVED, LOOSE, FREE = "bridge", "curved bead", "loose end", "no anchor"


# ---------------------------------------------------------------------------
# Closed-form shapes
# ---------------------------------------------------------------------------

def max_span(hang_length):
    """Longest span (mm) a catenary of this material can hold."""
    return SPAN_LIMIT * hang_length


def hold_length(hang_length, height):
    """Longest loose end (mm) that carries itself: root moment = plastic moment."""
    return math.sqrt(hang_length * height / 2.0)


def strength_parameter(span, hang_length):
    """Catenary parameter a of a straight bridge, or None when it breaks.

    a * cosh(span / 2a) = hang_length: the tension at the anchors is the strength.
    """
    if span > max_span(hang_length):
        return None
    low, high = span / (2.0 * _U_LIMIT), hang_length
    for _ in range(60):
        mid = 0.5 * (low + high)
        if mid * math.cosh(span / (2.0 * mid)) < hang_length:
            low = mid
        else:
            high = mid
    return high


def slack_parameter(span, length):
    """Catenary parameter a of a bead longer than its span, or None when straight.

    sinh(u) / u = length / span, with u = span / 2a.
    """
    ratio = length / span
    if ratio <= 1.0 + 1e-9:
        return None
    low, high = 0.0, 10.0
    for _ in range(60):
        mid = 0.5 * (low + high)
        if mid > 0 and math.sinh(mid) / mid > ratio:
            high = mid
        else:
            low = mid
    return span / (2.0 * high)


def catenary_sag(span, hang_length):
    """Midspan sag (mm) of a straight bridge, or None when it breaks."""
    if span <= 0:
        return 0.0
    a = strength_parameter(span, hang_length)
    return None if a is None else a * (math.cosh(span / (2.0 * a)) - 1.0)


def hanging_shape(span, length, hang_length):
    """How a bead between two anchors hangs: (drop, broken).

    span: straight distance between the anchors. length: bead length between them.
    drop(s) is the fall (mm) at a share s (0..1) of the bead's length.
    """
    if span < _LOOP_CHORD * length:
        return (lambda s: length * min(s, 1.0 - s)), length / 2.0 > hang_length
    a = strength_parameter(span, hang_length)
    broken = a is None
    if broken:
        a = span / (2.0 * _U_LIMIT)
    slack = slack_parameter(span, length)
    if slack is not None and slack < a:
        a = slack
        broken = broken or a * math.cosh(span / (2.0 * a)) > hang_length
    top = math.cosh(span / (2.0 * a))
    return (lambda s: a * (top - math.cosh((s - 0.5) * span / a))), broken


def touchdown_shape(span, depth, hang_length):
    """drop(s) of a bridge too long to hold that lands at depth (mm) below its anchors.

    Each end hangs in a catenary at the material's strength until it touches.
    depth must be smaller than the hang length.
    """
    a = hang_length - depth
    reach = a * math.acosh(hang_length / a)

    def drop(s):
        free = reach - span * min(s, 1.0 - s)
        return hang_length - a * math.cosh(max(free, 0.0) / a) if free < reach else 0.0

    return drop


# ---------------------------------------------------------------------------
# Input
# ---------------------------------------------------------------------------

def layers_from_paths(paths, tolerance):
    """Group paths into layers by height, lowest first.

    paths: lists of points. Paths whose median height is within tolerance (mm)
    of the lowest one in the group share a layer and keep their order. Returns
    the nested layers/paths/(x, y, z) that simulate_sag and
    supportlib.analyze_support take.
    """
    items = [pts for pts in sl.layer_paths(paths) if pts]
    heights = [sorted(p[2] for p in pts)[len(pts) // 2] for pts in items]
    layers = []
    start = None
    for i in sorted(range(len(items)), key=lambda k: heights[k]):
        if start is None or heights[i] - start > tolerance:
            layers.append([])
            start = heights[i]
        layers[-1].append(i)
    return [[items[i] for i in sorted(layer)] for layer in layers]


# ---------------------------------------------------------------------------
# Result
# ---------------------------------------------------------------------------

class SagReport(object):
    """Result of simulate_sag.

    points, sags, widths, broken: nested layers / paths / points. points are the
        sagged (x, y, z): the input vertices (repeated ones merged) plus samples
        where the bead hangs.
        sags is the drop (mm) of each point, widths the bead width there, broken
        True on beads past what the material holds.
    runs: one dict per hanging bead: kind (BRIDGE, CURVED, LOOSE or FREE), layer
        (from 0), span (mm, straight between the anchors, or the length of a loose
        bead), length, sag (largest drop), broken, point (where), region.
    warnings: readable notes about the input.
    """

    def __init__(self, profile, bead_width, layer_height, points, sags, widths, broken, runs, warnings):
        self.profile = profile
        self.bead_width = bead_width
        self.layer_height = layer_height
        self.points = points
        self.sags = sags
        self.widths = widths
        self.broken = broken
        self.runs = runs
        self.warnings = warnings

    @property
    def hang_length(self):
        return self.profile["hang_length"]

    @property
    def max_sag(self):
        return max([r["sag"] for r in self.runs] or [0.0])

    @property
    def broken_count(self):
        return len(set(r["region"] for r in self.runs if r["broken"]))

    def regions(self):
        """Hanging beads stacked over the same gap, as lists of runs from the bottom up."""
        grouped = {}
        for run in self.runs:
            grouped.setdefault(run["region"], []).append(run)
        return [grouped[key] for key in sorted(grouped)]

    def summary(self):
        """One line for a component message."""
        head = "{}, hang length {:g} mm".format(self.profile["name"], self.hang_length)
        regions = self.regions()
        if not regions:
            return "{}: nothing hangs.".format(head)
        text = "{}: {} hanging area{}, sag up to {:.1f} mm".format(
            head, len(regions), "s" if len(regions) != 1 else "", self.max_sag)
        if self.broken_count:
            text += ", {} would break (longest span that holds: {:.0f} mm)".format(
                self.broken_count, max_span(self.hang_length))
        return text + "."

    def report_lines(self):
        """Readable report: summary, one line per hanging area, warnings."""
        lines = [self.summary(), "Bead {:g} x {:g} mm, loose ends hold up to {:.0f} mm.".format(
            self.bead_width, self.layer_height, hold_length(self.hang_length, self.layer_height))]
        for region in self.regions():
            first = min(r["layer"] for r in region) + 1
            last = max(r["layer"] for r in region) + 1
            worst = max(region, key=lambda r: (r["broken"], r["sag"]))
            x, y, z = worst["point"]
            lines.append("  {}: {} of {:.1f} mm, sag {:.1f} mm{} at ({:.0f}, {:.0f}, {:.0f})".format(
                "Layer {}".format(first) if first == last else "Layers {}-{}".format(first, last),
                worst["kind"], worst["span"], worst["sag"], ", BREAKS" if worst["broken"] else "", x, y, z))
        lines.extend("Warning: " + w for w in self.warnings)
        return lines


# ---------------------------------------------------------------------------
# Simulation
# ---------------------------------------------------------------------------

class _Sample(object):
    """A point along a bead: where it is printed and where it ends up."""

    __slots__ = ("x", "y", "z", "path", "keep", "held", "air", "nx", "ny", "drop", "narrow", "broken")

    def __init__(self, x, y, z, path, keep):
        self.x, self.y, self.z = x, y, z  # printed position
        self.path = path
        self.keep = keep  # part of the output (input vertex, or on a hanging bead)
        self.held = self.air = False
        self.nx, self.ny = x, y  # plan position after sagging
        self.drop = 0.0
        self.narrow = 1.0
        self.broken = False

    def settled(self):
        return self.nx, self.ny, self.z - self.drop


def _between(a, b, t):
    return _Sample(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, b.path, False)


def _plan(a, b):
    return math.hypot(b.x - a.x, b.y - a.y)


class _Deposit(object):
    """Everything printed so far, after sagging."""

    def __init__(self, width, height, bed_z):
        self.width = width
        self.height = height
        self.bed_z = bed_z  # toolpath height of a bead lying on the plate
        self.contact = CONTACT_SHARE * height
        self.layers = []  # (BeadIndex, {id: (sag0, sag1, region)}, highest z)

    def add_layer(self, segments):
        """segments: list of ((x0, y0, z0, x1, y1, z1), sag0, sag1, region)."""
        if not segments:
            return
        index = sl.BeadIndex(self.width)
        info = {}
        for i, (seg, sag0, sag1, region) in enumerate(segments):
            index.add(i, seg)
            info[i] = (sag0, sag1, region)
        self.layers.append((index, info, max(max(s[0][2], s[0][5]) for s in segments)))

    def _below(self, x, y):
        """(distance, gap, region) of the beads of the last layer near a point.

        Printed heights are taken as touching, so the gap is what the bead below sagged.
        """
        if not self.layers:
            return []
        index, info, _ = self.layers[-1]
        hits = []
        for dist, _z, i, t in index.within(x, y, self.width):
            sag0, sag1, region = info[i]
            hits.append((dist, sag0 + (sag1 - sag0) * t, region))
        return hits

    def on_bed(self, z):
        return z - self.bed_z <= 0.5 * self.height

    def support(self, x, y, z):
        """(held, air): centreline over a bead that carries it / nothing within a bead width."""
        if self.on_bed(z):
            return True, False
        hits = self._below(x, y)
        if not hits:
            return False, True
        nearest = min(hits, key=lambda h: h[0])
        if nearest[0] <= 0.5 * self.width:
            held = nearest[1] <= self.contact
            return held, not held
        return False, all(gap > self.contact for _, gap, _r in hits)

    def region(self, x, y):
        for _, _gap, region in sorted(self._below(x, y), key=lambda h: h[0]):
            if region is not None:
                return region
        return None

    def room(self, x, y, z, fall):
        """How far a bead at (x, y, z) can drop, at most fall, before it rests on something."""
        room = min(fall, max(0.0, z - self.bed_z))
        half = 0.5 * self.width
        # The bead right under the centreline, not every bead in reach: further
        # along a sagged bead lie its higher anchors, which carry nothing here.
        hits = self._below(x, y)
        under = min(hits, key=lambda hit: hit[0]) if hits else None
        if under is not None and (under[0] <= half or under[1] > self.contact):
            room = min(room, max(0.0, under[1]))
        for index, _info, top in reversed(self.layers[:-1]):
            if top + self.height <= z - room:
                break
            hit = index.nearest(x, y, half)
            if hit is not None:
                room = min(room, max(0.0, z - hit[1] - self.height))
        return room


def _chain_beads(paths, join):
    """Continuous beads as lists of samples. Paths joined end to start are one bead."""
    beads = []
    for k, pts in enumerate(paths):
        samples = [_Sample(p[0], p[1], p[2], k, True) for p in pts]
        if not samples:
            continue
        if beads and math.dist(beads[-1][-1].settled(), samples[0].settled()) <= join:
            beads[-1].extend(samples)
        else:
            beads.append(samples)
    return beads


def _arc_lengths(samples):
    arcs = [0.0]
    for a, b in zip(samples, samples[1:]):
        arcs.append(arcs[-1] + _plan(a, b))
    return arcs


def _sample_bead(vertices, step, deposit):
    """Vertices plus samples every step, and one where the bead leaves the material below."""
    def judge(sample):
        sample.held, sample.air = deposit.support(sample.x, sample.y, sample.z)
        return sample

    out = [judge(vertices[0])]
    for a, b in zip(vertices, vertices[1:]):
        count = max(1, int(math.ceil(_plan(a, b) / step)))
        for k in range(1, count + 1):
            new = judge(b if k == count else _between(a, b, k / float(count)))
            last = out[-1]
            if new.held != last.held and _plan(last, new) > 1e-6:
                low, high = 0.0, 1.0  # last side, new side
                for _ in range(10):
                    mid = 0.5 * (low + high)
                    probe = _between(last, new, mid)
                    if deposit.support(probe.x, probe.y, probe.z)[0] == last.held:
                        low = mid
                    else:
                        high = mid
                edge = _between(last, new, low if last.held else high)
                edge.held = True
                out.append(edge)
            out.append(new)
    return out


def _air_runs(samples, arcs, width):
    """(first, last, start anchored, end anchored) sample indices of each hanging stretch.

    A stretch starts from samples in the air and grows to where the centreline is
    over material again, by at most a bead width (a bead that only touches
    sideways further on is an overhang, not a bridge). Anchors are included.
    """
    runs = []
    n = len(samples)
    i = floor = 0
    while i < n:
        if not samples[i].air:
            i += 1
            continue
        first = last = i
        while last + 1 < n and samples[last + 1].air:
            last += 1
        start, end = first, last
        while start > floor and not samples[start].held and arcs[first] - arcs[start] <= width:
            start -= 1
        while end < n - 1 and not samples[end].held and arcs[end] - arcs[last] <= width:
            end += 1
            if samples[end].air:
                last = end
        runs.append((start, end, not samples[start].air, not samples[end].air))
        floor = end
        i = end + 1
    return runs


def _hang_between(run, arcs, deposit, hang_length):
    """Bridge or curved bead: sets the samples, returns (kind, span, broken)."""
    a, b = run[0], run[-1]
    length = arcs[-1]
    span = _plan(a, b)
    drop, broken = hanging_shape(span, length, hang_length)
    if broken and span > max_span(hang_length):
        # Too long to hold, but it may land before it breaks.
        cx, cy = 0.5 * (a.x + b.x), 0.5 * (a.y + b.y)
        depth = deposit.room(cx, cy, 0.5 * (a.z + b.z), drop(0.5))
        if depth < min(drop(0.5), hang_length):
            drop, broken = touchdown_shape(span, depth, hang_length), False
    for sample, arc in zip(run[1:-1], arcs[1:-1]):
        s = arc / length
        fall = drop(s)
        if fall <= 0:
            continue
        cx, cy = a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s
        sample.drop = deposit.room(cx, cy, sample.z, fall)
        if sample.drop < fall:  # rests on something: it only swings part of the way
            sample.drop = min(fall, deposit.room(sample.x, sample.y, sample.z, fall))
        share = sample.drop / fall
        sample.nx = sample.x + (cx - sample.x) * share
        sample.ny = sample.y + (cy - sample.y) * share
    settled = [p.settled() for p in run]
    printed = sum(math.dist((p.x, p.y, p.z), (q.x, q.y, q.z)) for p, q in zip(run, run[1:]))
    final = sum(math.dist(p, q) for p, q in zip(settled, settled[1:]))
    narrow = min(1.0, printed / final) if final > 0 else 1.0
    for sample in run[1:-1]:
        sample.narrow = narrow
    straight = span >= sl.BRIDGE_STRAIGHTNESS * length
    return (BRIDGE if straight else CURVED), span, broken


def _point_at(run, arcs, arc):
    """Printed (x, y, z) at a length along the run."""
    for k in range(1, len(run)):
        if arc <= arcs[k] or k == len(run) - 1:
            size = arcs[k] - arcs[k - 1]
            t = min(1.0, (arc - arcs[k - 1]) / size) if size > 0 else 0.0
            p = _between(run[k - 1], run[k], t)
            return p.x, p.y, p.z


def _hang_loose(run, arcs, deposit, hang_length):
    """Loose end anchored at run[0]: folds down past the length it can carry."""
    hold = hold_length(hang_length, deposit.height)
    if arcs[-1] <= hold:
        return False
    x, y, z = _point_at(run, arcs, hold)
    room = deposit.room(x, y, z, arcs[-1] - hold)
    for sample, arc in zip(run, arcs):
        if arc <= hold:
            continue
        past = arc - hold
        if past <= room:
            sample.nx, sample.ny, height = x, y, z - past
        else:  # touched down: the rest lies along the path
            sample.nx, sample.ny, printed = _point_at(run, arcs, arc - room)
            height = printed - deposit.room(sample.nx, sample.ny, printed, math.inf)
        sample.drop = max(0.0, sample.z - height)
    return True


def simulate_sag(layers, bead_width, profile=None, layer_height=None, sample_dist=None):
    """Where a layered toolpath ends up once unsupported beads sag.

    layers: list of layers in print order, as for supportlib.analyze_support (see
        layers_from_paths to build them from loose paths).
    bead_width: printed bead width (mm), > 0.
    profile: dict from supportlib.get_material_profile, or a material id/name.
    layer_height: bead height (mm). Default: the typical rise between layers.
    sample_dist: spacing (mm) of the points on hanging beads. Default a quarter
        of the bead width.

    Returns a SagReport. Raises iolib.ValidationError for invalid values.
    """
    if not isinstance(profile, dict) or "hang_length" not in profile:
        profile = sl.get_material_profile(profile)
    hang_length = io.validate_scalar("hang_length", profile["hang_length"], min_value=0, allow_zero=False)
    w = io.validate_scalar("bead_width", bead_width, min_value=0, allow_zero=False)
    step = io.validate_scalar("sample_dist", sample_dist if sample_dist is not None else w / 4.0,
                              min_value=0, allow_zero=False)
    layers = [sl.layer_paths(layer) for layer in io.as_list(layers)]
    heights = [sorted(p[2] for path in layer for p in path) for layer in layers]
    medians = [zs[len(zs) // 2] for zs in heights if zs]
    if layer_height is None:
        rises = sorted(b - a for a, b in zip(medians, medians[1:]) if b - a > 1e-4)
        layer_height = rises[len(rises) // 2] if rises else 0.5 * w
    h = io.validate_scalar("layer_height", layer_height, min_value=0, allow_zero=False)

    warnings = []
    climbing = sum(1 for layer in layers for path in layer
                   if path and max(p[2] for p in path) - min(p[2] for p in path) > 1.5 * h)
    if climbing:
        warnings.append("{} path{} climb{} more than a layer height. Split spirals into one path per turn, "
                        "or each turn is not seen as support for the next.".format(
                            climbing, "s" if climbing > 1 else "", "" if climbing > 1 else "s"))

    deposit = _Deposit(w, h, min([zs[0] for zs in heights if zs] or [0.0]))
    out_points, out_sags, out_widths, out_broken, runs = [], [], [], [], []
    region_count = 0
    for li, layer in enumerate(layers):
        placed = [[] for _ in layer]
        segments = []
        for vertices in _chain_beads(layer, JOIN_SHARE * w):
            samples = _sample_bead(vertices, step, deposit)
            closed = (len(samples) > 3 and
                      math.dist(samples[0].settled(), samples[-1].settled()) <= JOIN_SHARE * w)
            ordered = samples
            if closed and any(s.air for s in samples):
                # Start a loop where it is held, so a seam in the air is not a loose end.
                seam = next((k for k, s in enumerate(samples[:-1]) if s.held), None)
                if seam is not None:
                    ordered = samples[seam:-1] + samples[:seam + 1]
            arcs = _arc_lengths(ordered)
            regions = {}
            for start, end, start_held, end_held in _air_runs(ordered, arcs, w):
                run = ordered[start:end + 1]
                run_arcs = [arc - arcs[start] for arc in arcs[start:end + 1]]
                if run_arcs[-1] <= 1e-6:
                    continue
                if start_held and end_held:
                    kind, span, broken = _hang_between(run, run_arcs, deposit, hang_length)
                elif start_held or end_held:
                    kind, span, broken = LOOSE, run_arcs[-1], False
                    if end_held:
                        backwards = run[::-1]
                        moved = _hang_loose(backwards, _arc_lengths(backwards), deposit, hang_length)
                    else:
                        moved = _hang_loose(run, run_arcs, deposit, hang_length)
                    if not moved:
                        continue
                else:
                    kind, span, broken = FREE, run_arcs[-1], False
                    for sample in run:
                        sample.drop = deposit.room(sample.x, sample.y, sample.z, math.inf)
                worst = max(run, key=lambda s: s.drop)
                region = next((r for r in (deposit.region(s.x, s.y) for s in (worst, run[len(run) // 2]))
                               if r is not None), None)
                if region is None:
                    region = region_count
                    region_count += 1
                for sample in run:
                    sample.keep = True
                    sample.broken = broken
                    regions[id(sample)] = region
                runs.append({"kind": kind, "layer": li, "span": span, "length": run_arcs[-1],
                             "sag": worst.drop, "broken": broken, "point": worst.settled(), "region": region})
            if closed and ordered is not samples:
                # The seam was dropped from the rotated loop: it settles where its twin does.
                first, last = samples[0], samples[-1]
                last.nx, last.ny, last.drop = first.nx, first.ny, last.z - (first.z - first.drop)
                last.narrow, last.broken = first.narrow, first.broken
                last.drop = max(0.0, last.drop)
                if id(first) in regions:
                    regions[id(last)] = regions[id(first)]
            kept = [s for s in samples if s.keep]
            for sample in kept:
                path = placed[sample.path]
                if not path or math.dist(path[-1].settled(), sample.settled()) > 1e-6:
                    path.append(sample)
            for a, b in zip(kept, kept[1:]):
                p, q = a.settled(), b.settled()
                if math.hypot(q[0] - p[0], q[1] - p[1]) > 1e-6:
                    both = id(a) in regions and id(b) in regions
                    segments.append((p + q, a.drop, b.drop, regions[id(a)] if both else None))
        deposit.add_layer(segments)
        out_points.append([[s.settled() for s in path] for path in placed])
        out_sags.append([[s.drop for s in path] for path in placed])
        out_widths.append([[w * s.narrow for s in path] for path in placed])
        out_broken.append([[s.broken for s in path] for path in placed])
    return SagReport(profile, w, h, out_points, out_sags, out_widths, out_broken, runs, warnings)
