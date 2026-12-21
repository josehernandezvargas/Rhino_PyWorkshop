# coding: utf-8
"""Headless tests for libs/supportlib.py (plain CPython, no Rhino).

Run from the repo root:  python tests/test_supportlib.py   (or: python -m pytest -q tests)
The cases mirror gcode-review's src/analysis/support.test.ts, so both
implementations can be checked against the same expectations.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'libs'))
import supportlib as sl  # noqa: E402
import iolib as io  # noqa: E402

PLA = sl.get_material_profile('pla')
CONCRETE = sl.get_material_profile('concrete')


def build(layer_beads, dz=0.2):
    """One layer per entry, each a list of beads (x0, y0, x1, y1) at z = dz * (k + 1)."""
    layers = []
    for k, beads in enumerate(layer_beads):
        z = dz * (k + 1)
        layers.append([[(x0, y0, z), (x1, y1, z)] for x0, y0, x1, y1 in beads])
    return layers


def flat(report):
    return [c for layer in report.classes for path in layer for c in path]


def test_vertical_wall_passes():
    report = sl.analyze_support(build([[(0, 0, 10, 0)]] * 5), 0.4, PLA)
    assert report.groups == []
    assert all(c == sl.OK for c in flat(report))
    assert abs(report.stats['median_layer_height'] - 0.2) < 1e-9


def test_leaning_wall_is_one_steep_overhang():
    # 0.3 mm step per 0.2 mm layer = 56 deg from vertical; beads still overlap.
    layers = build([[(0, 0.3 * k, 10, 0.3 * k)] for k in range(5)])
    report = sl.analyze_support(layers, 0.4, PLA)
    assert report.count('steep-overhang') == 1
    assert report.groups[0]['issues'][0]['message'].startswith('Layers 2-5:')
    assert flat(report)[4] == sl.STEEP
    assert report.stats['max_overhang'] > 55
    # 0.3 mm of a 0.4 mm bead = 75% per layer
    assert abs(report.stats['max_overhang_pct'] - 75.0) < 1.0
    assert '75% of the bead width' in report.groups[0]['issues'][0]['message']
    lenient = sl.get_material_profile('pla', max_overhang=60)
    assert sl.analyze_support(layers, 0.4, lenient).count('steep-overhang') == 0


def test_lean_within_limit_passes():
    layers = build([[(0, 0.1 * k, 10, 0.1 * k)] for k in range(5)])
    assert sl.analyze_support(layers, 0.4, PLA).groups == []


def test_percentage_limit():
    # 0.1 mm step on a 0.4 mm bead = 25% per layer, 26.6 deg: fine by angle,
    # steep with a 20% limit.
    layers = build([[(0, 0.1 * k, 10, 0.1 * k)] for k in range(5)])
    strict = sl.get_material_profile('pla', max_overhang_pct=20)
    report = sl.analyze_support(layers, 0.4, strict)
    assert report.count('steep-overhang') == 1
    assert '20% of bead width' in report.summary()


def test_bridge_anchored_both_ends():
    layers = build([[(0, 0, 2, 0), (20, 0, 22, 0)], [(0, 0, 22, 0)]])
    report = sl.analyze_support(layers, 0.4, PLA)
    assert report.groups == []
    assert report.classes[1][0][0] == sl.BRIDGE
    assert report.stats['bridge_count'] == 1
    assert report.stats['longest_bridge'] > 17
    strict = sl.analyze_support(layers, 0.4, sl.get_material_profile('pla', max_bridge=10))
    assert strict.count('long-bridge') == 1
    assert strict.classes[1][0][0] == sl.LONG_BRIDGE


def test_loose_end_is_unsupported():
    report = sl.analyze_support(build([[(0, 0, 2, 0)], [(0, 0, 10, 0)]]), 0.4, PLA)
    assert report.count('unsupported') == 1
    assert report.classes[1][0][0] == sl.UNSUPPORTED
    assert 'one loose end' in report.groups[0]['issues'][0]['message']


def test_class_lengths_add_up():
    layers = []
    for k in range(8):
        y = 0 if k < 3 else 0.3 * (k - 2)
        layers.append([(j * 0.5, y, (j + 1) * 0.5, y) for j in range(20)])
    report = sl.analyze_support(build(layers), 0.4, PLA)
    s = report.stats
    total = s['ok'] + s['near_limit'] + s['bridge'] + s['steep'] + s['long_bridge'] + s['unsupported']
    assert abs(total - s['extruded']) < 1e-6
    assert all(sl.OK <= c <= sl.UNSUPPORTED for c in flat(report))
    assert [g['count'] for g in report.groups] == [1]


def test_sliver_over_edge_not_flagged():
    report = sl.analyze_support(build([[(0, 0, 19.8, 0)], [(0, 0, 20, 0)]]), 0.4, PLA)
    assert report.groups == []
    assert report.classes[1][0][0] == sl.OK


def test_bead_scale_warning():
    report = sl.analyze_support(build([[(0, 0, 10, 0)], [(0, 0, 10, 0)]]), 0.4, CONCRETE)
    assert len(report.warnings) >= 2
    assert 'Bead width' in report.warnings[0]


def test_large_format_concrete():
    # 40 mm beads, 15 mm layers, 3 mm step per layer (11 deg): fine.
    layers = build([[(0, 3 * k, 2000, 3 * k)] for k in range(4)], dz=15)
    report = sl.analyze_support(layers, 40, CONCRETE)
    assert report.groups == []
    assert report.warnings == []
    assert abs(report.stats['max_overhang_pct'] - 7.5) < 0.5


def test_concrete_corbel_past_20_deg():
    # 10 mm layers, 30 mm bead, 5 mm step per layer = 26.6 deg: steep for concrete.
    layers = build([[(0, 5 * k, 1000, 5 * k)] for k in range(6)], dz=10)
    report = sl.analyze_support(layers, 30, CONCRETE)
    assert report.count('steep-overhang') == 1
    assert 'Concrete' in report.summary()


def test_concrete_cannot_bridge_but_narrow_gap_is_covered():
    # A 20 mm gap under a 30 mm bead is covered by the bead itself...
    narrow = build([[(0, 0, 100, 0), (120, 0, 220, 0)], [(0, 0, 220, 0)]], dz=10)
    assert sl.analyze_support(narrow, 30, CONCRETE).groups == []
    # ...a 200 mm span is a bridge concrete cannot print.
    wide = build([[(0, 0, 100, 0), (300, 0, 400, 0)], [(0, 0, 400, 0)]], dz=10)
    report = sl.analyze_support(wide, 30, CONCRETE)
    assert report.count('long-bridge') == 1


def test_inputs_points_and_single_path_layers():
    class P(object):
        def __init__(self, x, y, z):
            self.X, self.Y, self.Z = x, y, z
    layers = [[P(0, 0, 10 * (k + 1)), P(500, 0, 10 * (k + 1))] for k in range(3)]  # one path per layer, no nesting
    report = sl.analyze_support(layers, 30, 'Concrete')
    assert report.groups == []
    assert len(report.classes) == 3 and len(report.classes[0]) == 1


def test_profiles():
    assert sl.match_material('3DCP mortar') == 'concrete'
    assert sl.match_material('Clay / terracotta') == 'clay'
    assert sl.get_material_profile()['id'] == 'concrete'
    assert sl.get_material_profile('concrete')['max_overhang'] == 20.0
    for bad in ({'material': 'unobtainium'}, {'max_overhang': 95}, {'max_bridge': -1}):
        try:
            sl.get_material_profile(**bad)
        except io.ValidationError:
            continue
        raise AssertionError('accepted {}'.format(bad))
    assert 'Concrete' in sl.analyze_support([], 30).summary()


if __name__ == '__main__':
    fns = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for f in fns:
        f()
        print('ok ', f.__name__)
    print('{} tests passed'.format(len(fns)))
