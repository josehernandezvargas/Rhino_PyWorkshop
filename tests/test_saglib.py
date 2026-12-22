# coding: utf-8
"""Headless tests for libs/saglib.py (plain CPython, no Rhino).

Run from the repo root:  python tests/test_saglib.py   (or: python -m pytest -q tests)
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'libs'))
import iolib as io  # noqa: E402
import saglib as sag  # noqa: E402
import supportlib as sl  # noqa: E402

W, H, HANG = 20.0, 10.0, 80.0
CONCRETE = sl.get_material_profile('concrete', hang_length=HANG)


def pillars(gap, layers=6, reach=100.0):
    """Two walls along x with their ends `gap` apart (measured at the bead edges)."""
    edge = W / 2.0
    return [[[(-reach, 0, H * (k + 1)), (-edge, 0, H * (k + 1))],
             [(gap + edge, 0, H * (k + 1)), (gap + reach, 0, H * (k + 1))]] for k in range(layers)]


def bridge(gap, count=1, layers=6, reach=100.0):
    top = [[[(-reach, 0, H * (layers + k + 1)), (gap + reach, 0, H * (layers + k + 1))]] for k in range(count)]
    return sag.simulate_sag(pillars(gap, layers, reach) + top, W, CONCRETE)


def test_catenary_values():
    # Table of the approved plan: 1 kPa mortar, 2140 kg/m3 -> 82.5 mm.
    hang = math.sqrt(3) * 1000 / (2140 * 9.81) * 1000
    for span, expected in ((20, 0.6), (40, 2.5), (60, 6.0), (80, 11.6), (100, 21.8)):
        assert abs(sag.catenary_sag(span, hang) - expected) < 0.05
    assert abs(sag.max_span(hang) - 109) < 1
    assert sag.catenary_sag(110, hang) is None
    # Short spans follow span^2 / (8 * hang length).
    assert abs(sag.catenary_sag(10, hang) / (100 / (8 * hang)) - 1) < 0.01


def test_tension_at_anchor_is_the_strength():
    a = sag.strength_parameter(90, HANG)
    assert abs(a + sag.catenary_sag(90, HANG) - HANG) < 1e-6


def test_slack_catenary_has_the_bead_length():
    span, length = 60.0, 80.0
    a = sag.slack_parameter(span, length)
    assert abs(2 * a * math.sinh(span / (2 * a)) - length) < 1e-6
    assert sag.slack_parameter(60, 60) is None


def test_supported_wall_does_not_move():
    wall = [[[(0, 0, H * (k + 1)), (300, 0, H * (k + 1)), (300, 200, H * (k + 1))]] for k in range(8)]
    report = sag.simulate_sag(wall, W, CONCRETE)
    assert report.runs == [] and 'nothing hangs' in report.summary()
    assert report.points == [[[tuple(float(c) for c in p) for p in path] for path in layer] for layer in wall]
    assert all(s == 0 for layer in report.sags for path in layer for s in path)


def test_leaning_wall_that_touches_below_does_not_move():
    wall = [[[(0, 0.7 * W * k, H * (k + 1)), (300, 0.7 * W * k, H * (k + 1))]] for k in range(5)]
    assert sag.simulate_sag(wall, W, CONCRETE).runs == []


def test_bridge_matches_the_catenary():
    for gap in (40, 60, 80):
        run, = bridge(gap).runs
        assert run['kind'] == sag.BRIDGE and not run['broken']
        assert abs(run['span'] - gap) < 0.05
        assert abs(run['sag'] - sag.catenary_sag(gap, HANG)) < 0.1


def test_stretched_bridge_gets_narrower():
    report = bridge(80)
    path = report.points[-1][0]
    final = sum(math.dist(p, q) for p, q in zip(path, path[1:]))
    width = min(report.widths[-1][0])
    assert width < W
    # Same volume over the 80 mm that hang.
    assert abs(width * (final - 200) - W * 80) < 1.0


def test_bridge_past_the_limit_breaks():
    report = bridge(120)
    assert report.runs[0]['broken'] and report.broken_count == 1
    assert any(report.broken[-1][0]) and not report.broken[-1][0][0]
    assert 'would break' in report.summary()


def test_long_bridge_that_lands_first_does_not_break():
    report = bridge(300, layers=2)
    run, = report.runs
    assert not run['broken'] and abs(run['sag'] - 2 * H) < 1e-6


def test_sag_fades_over_the_next_layers():
    report = bridge(60, count=12)
    sags = [r['sag'] for r in report.runs]
    assert sags == sorted(sags, reverse=True) and 4 <= len(sags) <= 9
    assert len(report.regions()) == 1
    # No bead ends up inside the one below.
    for upper, lower in zip(report.sags[7:], report.sags[6:]):
        assert max(upper[0]) <= max(lower[0]) + 1e-6


def test_curved_bead_hangs_lower_and_swings_in():
    arc = [(30 - 40 * math.cos(math.pi * i / 12), 40 * math.sin(math.pi * i / 12), 70) for i in range(13)]
    report = sag.simulate_sag(pillars(60) + [[[(-100, 0, 70)] + arc + [(160, 0, 70)]]], W, CONCRETE)
    run, = report.runs
    assert run['kind'] == sag.CURVED
    assert run['sag'] > 2 * sag.catenary_sag(60, HANG)
    assert max(p[1] for p in report.points[-1][0]) < 20


def test_loose_end_folds_down_either_way():
    base = [[[(-100, 0, H * (k + 1)), (0, 0, H * (k + 1))]] for k in range(6)]
    hold = sag.hold_length(HANG, H)
    top = [(-100, 0, 70), (120, 0, 70)]
    for path in (top, top[::-1]):
        report = sag.simulate_sag(base + [[path]], W, CONCRETE)
        run, = report.runs
        assert run['kind'] == sag.LOOSE and abs(run['sag'] - 60) < 1e-6
        ends = report.points[-1][0]
        tip = ends[-1] if path is top else ends[0]
        # On the plate, shortened by the piece that hangs vertically.
        assert abs(tip[2] - H) < 1e-6 and abs(tip[0] - 60) < 1e-6
    short = [(-100, 0, 70), (W / 2 + 0.9 * hold, 0, 70)]
    assert sag.simulate_sag(base + [[short]], W, CONCRETE).runs == []


def test_bead_without_anchor_lands_on_what_is_below():
    base = [[[(0, 0, H), (100, 0, H)]], [[(0, 200, 2 * H), (100, 200, 2 * H)]]]
    for y, z in ((0, 2 * H), (100, H)):
        report = sag.simulate_sag(base + [[[(0, y, 5 * H), (100, y, 5 * H)]]], W, CONCRETE, layer_height=H)
        assert report.runs[-1]['kind'] == sag.FREE
        assert all(abs(p[2] - z) < 1e-6 for p in report.points[-1][0])


def test_seams_in_the_air_are_not_loose_ends():
    split = [[(-100, 0, 70), (20, 0, 70)], [(20, 0, 70), (160, 0, 70)]]
    report = sag.simulate_sag(pillars(60) + [split], W, CONCRETE)
    assert [r['kind'] for r in report.runs] == [sag.BRIDGE]
    first, second = report.points[-1]
    assert math.dist(first[-1], second[0]) < 1e-6
    base = pillars(60)
    for layer in base:
        z = layer[0][0][2]
        layer.append([(-100, 0, z), (-100, 150, z), (160, 150, z), (160, 0, z)])
    loop = [(30, 0, 70), (160, 0, 70), (160, 150, 70), (-100, 150, 70), (-100, 0, 70), (30, 0, 70)]
    report = sag.simulate_sag(base + [[loop]], W, CONCRETE)
    run, = report.runs
    assert run['kind'] == sag.BRIDGE and abs(run['span'] - 60) < 0.05
    assert math.dist(report.points[-1][0][0], report.points[-1][0][-1]) < 1e-6
    assert report.sags[-1][0][0] > 5


def test_layers_from_paths():
    paths = [[(0, 0, 20), (1, 0, 20)], [(0, 0, 10), (1, 0, 10)], [(5, 0, 10.5), (6, 0, 10.5)]]
    layers = sag.layers_from_paths(paths, 1.0)
    assert [len(layer) for layer in layers] == [2, 1]
    assert layers[1][0][0] == (0.0, 0.0, 20.0)


def test_inputs():
    spiral = [[(100 * math.cos(a / 5.0), 100 * math.sin(a / 5.0), 10 + a) for a in range(90)]]
    assert 'spiral' in sag.simulate_sag([spiral], W, CONCRETE, layer_height=H).warnings[0]
    assert sag.simulate_sag([], W).runs == []
    for bad in ({'bead_width': 0}, {'bead_width': W, 'sample_dist': 0}, {'bead_width': W, 'layer_height': -1}):
        try:
            sag.simulate_sag([[[(0, 0, 1), (1, 0, 1)]]], **bad)
        except io.ValidationError:
            continue
        raise AssertionError('accepted {}'.format(bad))
    try:
        sl.get_material_profile('concrete', hang_length=0)
    except io.ValidationError:
        pass
    else:
        raise AssertionError('accepted a hang length of 0')


if __name__ == '__main__':
    fns = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for f in fns:
        f()
        print('ok ', f.__name__)
    print('{} tests passed'.format(len(fns)))
