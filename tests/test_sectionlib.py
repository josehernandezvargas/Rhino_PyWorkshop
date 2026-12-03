# coding: utf-8
"""Headless tests for libs/sectionlib.py (plain CPython, no Rhino).

Run from the repo root:  python tests/test_sectionlib.py   (or: python -m pytest -q tests)
Needs shapely >= 2.0; the .thmz tests also need fairyfly-therm (skipped without it).
"""
import json
import math
import os
import shutil
import sys
import tempfile
import zipfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'libs'))
import iolib as io  # noqa: E402
import sectionlib as sl  # noqa: E402

from shapely.ops import unary_union  # noqa: E402

try:
    import fairyfly_therm  # noqa: F401
    HAS_FAIRYFLY = True
except ImportError:
    HAS_FAIRYFLY = False

DEMO = {v['id']: v for v in sl.demo_variants()}
CONTOUR = DEMO['A_amp50_td150_cl30_contour']
OPEN = DEMO['A_amp50_td150_cl30']


def _section(variant, layer=0, **overrides):
    settings = sl.resolve_settings(variant.get('settings'), overrides)
    return sl.build_section(variant['layers'][layer]['paths'], settings,
                            sl.Frame.from_dict(variant.get('frame')), 'test')


def _transform(variant, angle_deg, dx, dy, mirror=False):
    """Copy of a variant moved and rotated (optionally mirrored across the wall line)."""
    a = math.radians(angle_deg)
    ca, sa = math.cos(a), math.sin(a)

    def tr(p):
        x, y = p[0], (-p[1] if mirror else p[1])
        return [x * ca - y * sa + dx, x * sa + y * ca + dy]

    layers = [{'index': lyr['index'], 'z': lyr['z'],
               'paths': [{'points': [tr(p) for p in path['points']], 'closed': path['closed']}
                         for path in lyr['paths']]} for lyr in variant['layers']]
    origin = tr([0, 0])
    end = tr([1, 0])
    frame = {'origin': origin, 'x_axis': [end[0] - origin[0], end[1] - origin[1]]}
    return sl.make_variant(variant['id'], layers, variant['params'], frame=frame)


# ----------------------------------------------------------------------------- geometry
def test_shapes_fill_the_section_without_holes():
    for variant in DEMO.values():
        for layer in (0, 1):
            sec = _section(variant, layer)
            shapes = sec.concrete + sec.cavities
            assert all(not p.interiors for p in shapes), variant['id']
            union = unary_union(shapes)
            assert union.geom_type == 'Polygon' and not union.interiors, variant['id']
            assert abs(sum(p.area for p in shapes) - union.area) < 1e-3, variant['id']


def test_window_and_section_coordinates():
    sec = _section(CONTOUR)
    xs = [x for p in sec.concrete + sec.cavities for x, _ in p.exterior.coords]
    ys = [y for p in sec.concrete + sec.cavities for _, y in p.exterior.coords]
    assert abs(min(xs)) < 1e-6 and abs(max(xs) - 1000.0) < 1e-6
    assert abs(min(ys)) < 1e-6
    assert sec.metrics['window_length_mm'] == 1000.0
    assert sec.window == (1000.0, 2000.0)          # centred on the 3000 mm demo wall


def test_exterior_and_interior_chains():
    sec = _section(CONTOUR)
    ext, inn = sec.exterior[0], sec.interior[0]
    assert max(y for _, y in ext) < 1e-6           # flat exterior skin at y = 0
    assert min(y for _, y in inn) > 150            # interior skin
    for chain in (ext, inn):
        assert abs(min(x for x, _ in chain)) < 1e-6 and abs(max(x for x, _ in chain) - 1000) < 1e-6


def test_open_interior_face_follows_the_pattern():
    sec = _section(OPEN)
    inn = sec.interior[0]
    ys = [y for _, y in inn]
    assert max(ys) - min(ys) > 50                  # zig-zag interior face, not a straight skin


def test_rotation_and_translation_invariance():
    base = _section(CONTOUR).metrics
    moved = _transform(CONTOUR, 37.0, 5000.0, -1200.0)
    assert _section(moved).metrics == base


def test_mirrored_wall_with_exterior_plus_y():
    # OPEN has a flat exterior skin and a zig-zag interior face
    base = _section(OPEN)
    mirrored = _transform(OPEN, 0.0, 0.0, 0.0, mirror=True)
    right = _section(mirrored, exterior_side='+y')
    assert right.metrics == base.metrics
    span = lambda chain: max(y for _, y in chain) - min(y for _, y in chain)
    assert span(right.exterior[0]) < 1e-6 and span(right.interior[0]) > 50
    wrong = _section(mirrored)                     # default "-y": exterior on the zig-zag face
    assert span(wrong.exterior[0]) > 50 and span(wrong.interior[0]) < 1e-6


def test_frame_from_points_without_wall_line():
    variant = dict(CONTOUR, frame=None)
    assert _section(variant).metrics == _section(CONTOUR).metrics


def test_world_coordinates_round_trip():
    moved = _transform(CONTOUR, 20.0, 300.0, 400.0)
    sec = _section(moved)
    frame = sl.Frame.from_dict(moved['frame'])
    outer, _ = sec.world_rings('concrete')[0]
    for p in outer[:20]:
        x, y = frame.to_local(p)
        assert 1000 - 1e-6 <= x <= 2000 + 1e-6     # back inside the window in wall coordinates


def test_window_start_and_too_long_window():
    sec = _section(CONTOUR, window_start=600.0, window_length=500.0)
    assert sec.window == (600.0, 1100.0)
    try:
        _section(CONTOUR, window_start=0.0, window_length=500.0)   # cut through the open wall end
    except io.ValidationError as e:
        assert 'window_start' in str(e)
    else:
        raise AssertionError('expected ValidationError at the wall end')
    try:
        _section(CONTOUR, window_length=5000.0)
    except io.ValidationError as e:
        assert 'does not fit' in str(e)
    else:
        raise AssertionError('expected ValidationError')


def test_small_voids_become_concrete():
    a = _section(CONTOUR, min_cavity_area=25.0)
    b = _section(CONTOUR, min_cavity_area=1e9)     # every cavity counts as small
    assert b.metrics['n_cavities'] == 0 and b.metrics['cavity_area_mm2'] == 0
    assert abs(a.metrics['concrete_area_mm2'] + a.metrics['cavity_area_mm2']
               - b.metrics['concrete_area_mm2']) < 1e-3


# ----------------------------------------------------------------------------- settings / jobs
def test_settings_precedence_and_validation():
    s = sl.resolve_settings({'bead_width': 30, 'cavity_fill': 'air'}, {'bead_width': 25}, None)
    assert s['bead_width'] == 25.0 and s['cavity_fill'] == 'air' and s['window_length'] == 1000.0
    for bad in ({'colour': 'red'}, {'exterior_side': 'left'}, {'cavity_fill': 'eps'}, {'bead_width': 0},
                {'window_length': '1000'}):
        try:
            sl.resolve_settings(bad)
        except io.ValidationError:
            continue
        raise AssertionError('accepted {}'.format(bad))
    assert sl.resolve_settings({'_note': 'comment'})['bead_width'] == 20.0


def test_group_layers_by_z():
    paths = [([(0, 0, 10), (1, 0, 10)], False), ([(0, 0, 0), (1, 0, 0)], False),
             ([(0, 1, 10.2), (1, 1, 10.2)], False), ([(0, 0, 20)], False)]
    layers = sl.group_layers(paths)
    assert [lyr['z'] for lyr in layers] == [0.0, 10.0]
    assert [len(lyr['paths']) for lyr in layers] == [1, 2]
    assert [lyr['index'] for lyr in layers] == [0, 1]


def test_job_round_trip_and_params():
    tmp = tempfile.mkdtemp()
    try:
        v = sl.make_variant('A/amp 50', CONTOUR['layers'], {'amplitude': 50}, {'bead_width': 22},
                            CONTOUR['frame'])
        path = sl.save_variant(v, tmp)
        assert os.path.basename(path) == 'A_amp_50.json'
        loaded = sl.load_variants(tmp)[0]
        assert loaded['id'] == 'A/amp 50' and loaded['settings'] == {'bead_width': 22}
        with open(os.path.join(tmp, 'other.json'), 'w') as f:
            json.dump({'schema': 'something else'}, f)
        try:
            sl.load_variants(tmp)
        except io.ValidationError:
            pass
        else:
            raise AssertionError('accepted a foreign json file')
    finally:
        shutil.rmtree(tmp)
    assert sl.parse_params('amplitude=50; contact_length=2.5; pattern=A') == \
        {'amplitude': 50, 'contact_length': 2.5, 'pattern': 'A'}
    assert sl.parse_params('{"a": 1}') == {'a': 1}
    assert sl.parse_params(['a=1', 'b=2']) == {'a': 1, 'b': 2}
    assert sl.parse_params(None) == {}


# ----------------------------------------------------------------------------- exports
def test_svg_and_batch_without_thmz():
    tmp = tempfile.mkdtemp()
    try:
        sec = _section(CONTOUR)
        sl.write_svg(sec, os.path.join(tmp, 's.svg'))
        assert open(os.path.join(tmp, 's.svg')).read().startswith('<svg')
        rows = sl.process_variant(CONTOUR, tmp, overrides={'layers': 'all'}, write=False)
        assert [r['layer'] for r in rows] == [0, 1]
        assert rows[0]['p_amplitude'] == 50.0
    finally:
        shutil.rmtree(tmp)


def test_thmz_files():
    if not HAS_FAIRYFLY:
        print('   (skipped: fairyfly-therm not installed)')
        return
    tmp = tempfile.mkdtemp()
    try:
        for variant in (CONTOUR, OPEN):
            sl.save_variant(variant, os.path.join(tmp, 'jobs'))
        rows, errors = sl.run_batch(os.path.join(tmp, 'jobs'), os.path.join(tmp, 'out'),
                                    overrides={'layers': 'all', 'cavity_fill': 'air'}, workers=2)
        assert not errors and len(rows) == 4
        with zipfile.ZipFile(rows[0]['thmz']) as z:
            mats = z.read('Materials.xml').decode()
            model = z.read('Model.xml').decode()
        assert '3DCP printed concrete' in mats and 'Frame Cavity' in mats
        assert '<Name>Exterior</Name>' in model and '<Name>Interior</Name>' in model
        assert '<Name>Adiabatic</Name>' in model and '<FluxTag>Wall</FluxTag>' in model
        assert os.path.isfile(os.path.join(tmp, 'out', 'summary.csv'))
    finally:
        shutil.rmtree(tmp)


if __name__ == '__main__':
    fns = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for f in fns:
        f()
        print('ok ', f.__name__)
    print('{} tests passed'.format(len(fns)))
