# coding: utf-8
"""Headless tests for libs/ghlib.py (plain CPython, no Rhino).

Run from the repo root:  python tests/test_ghlib.py   (or: python -m pytest -q tests)

The docstring parser runs on the real scripts. The Grasshopper side
(sync_params, run_script) runs against small stand-ins for the component and a
stub Grasshopper.Kernel module, so it checks the logic, not Grasshopper itself.
"""
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'libs'))
import ghlib  # noqa: E402


def io_of(name):
    spec = ghlib.parse_script_io(ghlib.resolve_script(name))
    return ([(i['name'], i['access']) for i in spec['inputs']],
            [o['name'] for o in spec['outputs']])


# ---------------------------------------------------------------------------
# parser
# ---------------------------------------------------------------------------

def test_duet3d_delta():
    inputs, outputs = io_of('duet3d_delta')
    names = [n for n, _ in inputs]
    assert names == [
        'toolpath', 'nozzle', 'height', 'E', 'F', 'name', 'write', 'mode', 'step',
        'mixing_value', 'mix_tool', 'mix_step', 'tool', 'stacking', 'tool_offset',
        'base_layers', 'z_offset', 'flow_divisor', 'clean_line', 'clean_freq',
        'close_loops', 'home', 'metadata', 'destination', 'machine'], names
    access = dict(inputs)
    assert access['toolpath'] == 'list' and access['mixing_value'] == 'list'
    assert sum(1 for a in access.values() if a == 'list') == 2
    assert outputs == ['a', 'c', 'd', 'preview', 'points', 'mix']


def test_formats():
    doc = '''Title line
Inputs:
    crv: a curve (Curve).
    pts: points (list access).
        Continuation: with a colon, still the same entry.
    a, b: two inputs at once.
    data: nested data (tree access).

    late: after a blank line, same section.
Output:
    x: result.

Notes: not an output.
'''
    spec = ghlib.parse_docstring_io(doc)
    assert [(i['name'], i['access']) for i in spec['inputs']] == [
        ('crv', 'item'), ('pts', 'list'), ('a', 'item'), ('b', 'item'),
        ('data', 'tree'), ('late', 'item')]
    assert 'Continuation' in spec['inputs'][1]['description']
    assert [o['name'] for o in spec['outputs']] == ['x']


def test_bullets_markdown_and_types():
    doc = '''Required inputs
- toolpath: Curve or list of curves.
- nozzle: Nozzle diameter.

Outputs
-------
* **a** : lines.
* **b** *(optional output)* : points.

Inputs (expected as script globals):
    crvs (list of curves): slices.
    srf (surface): mapped surface.
'''
    spec = ghlib.parse_docstring_io(doc)
    assert [(i['name'], i['access']) for i in spec['inputs']] == [
        ('toolpath', 'list'), ('nozzle', 'item'), ('crvs', 'list'), ('srf', 'item')]
    assert [o['name'] for o in spec['outputs']] == ['a', 'b']


def test_table_format():
    inputs, outputs = io_of('krl/krl_preview')
    assert inputs[:3] == [('krl_code', 'list'), ('max_vel', 'item'), ('start_pt', 'item')]
    assert outputs[:2] == ['a', 'b']


def test_every_script_parses():
    # scripts with no Inputs/Outputs docstring keep hand-made params
    without = []
    for name in ghlib.list_scripts():
        inputs, outputs = io_of(name)
        if not inputs and not outputs:
            without.append(name)
    assert 'duet3d_delta' not in without
    print('    scripts without an Inputs/Outputs docstring:', ', '.join(without))


def test_resolve_script():
    p = ghlib.resolve_script('duet3d_delta')
    assert p.name == 'duet3d_delta.py'
    assert ghlib.resolve_script('duet3d_delta.py') == p
    assert ghlib.resolve_script(str(p)) == p
    assert ghlib.resolve_script('krl/krl_save').name == 'krl_save.py'
    for bad in ('', None, 'no_such_script'):
        try:
            ghlib.resolve_script(bad)
        except FileNotFoundError:
            pass
        else:
            raise AssertionError(bad)


# ---------------------------------------------------------------------------
# Grasshopper side, with stand-ins
# ---------------------------------------------------------------------------

class Access:
    def __init__(self, name):
        self.name = name

    def __str__(self):
        return 'GH_ParamAccess.' + self.name

    def __eq__(self, other):
        return str(self) == str(other)


def install_stub_grasshopper():
    kernel = types.ModuleType('Grasshopper.Kernel')
    kernel.GH_ParamAccess = types.SimpleNamespace(
        item=Access('item'), list=Access('list'), tree=Access('tree'))
    kernel.GH_ParameterSide = types.SimpleNamespace(Input='in', Output='out')
    kernel.GH_Document = types.SimpleNamespace(GH_ScheduleDelegate=lambda f: f)
    kernel.GH_RuntimeMessageLevel = types.SimpleNamespace(
        Remark='remark', Warning='warning', Error='error')
    gh = types.ModuleType('Grasshopper')
    gh.Kernel = kernel
    sys.modules['Grasshopper'] = gh
    sys.modules['Grasshopper.Kernel'] = kernel


class PList(list):
    @property
    def Count(self):
        return len(self)

    def Add(self, p):
        self.append(p)

    def Clear(self):
        self.clear()


class Param:
    def __init__(self, nick, access='item', wired=True):
        self.Name = self.NickName = nick
        self.Access = Access(access)
        self.Description = ''
        self.Optional = False
        self.wired = wired


class Params:
    def __init__(self, inputs, outputs):
        self.Input = PList(inputs)
        self.Output = PList(outputs)
        self.changed = 0

    def UnregisterInputParameter(self, p, isolate):
        self.Input.remove(p)

    def UnregisterOutputParameter(self, p, isolate):
        self.Output.remove(p)

    def RegisterInputParam(self, p):
        self.Input.append(p)

    def RegisterOutputParam(self, p):
        self.Output.append(p)

    def OnParametersChanged(self):
        self.changed += 1


class Doc:
    def __init__(self):
        self.scheduled = []

    def ScheduleSolution(self, delay, callback):
        self.scheduled.append(callback)


class Component:
    def __init__(self, inputs, outputs):
        self.Params = Params(inputs, outputs)
        self.Message = ''
        self.Name = self.NickName = 'Repo Script'
        self.InstanceGuid = 'guid-1'
        self.doc = Doc()
        self.messages = []
        self.expired = 0

    def CreateParameter(self, side, index):
        return Param('new', wired=False)

    def VariableParameterMaintenance(self):
        pass

    def OnPingDocument(self):
        return self.doc

    def ExpireSolution(self, recompute):
        self.expired += 1

    def AddRuntimeMessage(self, level, message):
        self.messages.append(message)


SPEC = {'inputs': [{'name': 'pts', 'description': 'points (list access)', 'access': 'list'},
                   {'name': 'n', 'description': 'count', 'access': 'item'}],
        'outputs': [{'name': 'a', 'description': 'result', 'access': 'item'}]}


def test_sync_params_keeps_wires_and_order():
    install_stub_grasshopper()
    n = Param('n')                      # kept, wired
    old = Param('old')                  # not in the spec: removed
    out = Param('out')                  # stdout output: always kept
    comp = Component([Param('script'), n, old], [Param('x'), out])
    assert not ghlib.params_in_sync(comp, SPEC)
    ghlib.sync_params(comp, SPEC)
    assert [p.NickName for p in comp.Params.Input] == ['script', 'pts', 'n']
    assert comp.Params.Input[2] is n and n.wired
    assert str(comp.Params.Input[1].Access) == 'GH_ParamAccess.list'
    assert [p.NickName for p in comp.Params.Output] == ['out', 'a']
    assert ghlib.params_in_sync(comp, SPEC)


def make_script(text):
    folder = tempfile.mkdtemp()
    path = os.path.join(folder, 'demo.py')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return path


DEMO = '''#! python3
"""Demo.

Inputs:
    pts: points (list access).
    n: count (int).
Output:
    a: pts repeated n times.
"""
ghenv.Component.Name = "Demo"
a = list(pts) * n
'''


def test_run_script_schedules_then_runs():
    install_stub_grasshopper()
    path = make_script(DEMO)
    comp = Component([Param('script')], [Param('out')])
    ghenv = types.SimpleNamespace(Component=comp)
    scope = {'ghenv': ghenv, 'script': path}
    # first solution: params are missing, an update is scheduled, nothing runs
    ghlib.run_script(ghenv, scope)
    assert comp.Message == 'updating...' and len(comp.doc.scheduled) == 1
    assert 'a' not in scope
    comp.doc.scheduled.pop()(comp.doc)
    assert comp.expired == 1
    assert [p.NickName for p in comp.Params.Input] == ['script', 'pts', 'n']
    # second solution: the script runs with the inputs and fills the outputs
    scope.update(pts=[1, 2], n=2)
    ghlib.run_script(ghenv, scope)
    assert scope['a'] == [1, 2, 1, 2]
    assert comp.Name == 'Demo' and comp.Message == 'demo'
    assert not comp.doc.scheduled


def test_run_script_pinned_has_no_script_input():
    install_stub_grasshopper()
    path = make_script(DEMO)
    comp = Component([Param('x')], [Param('out')])
    ghenv = types.SimpleNamespace(Component=comp)
    scope = {'ghenv': ghenv}
    ghlib.run_script(ghenv, scope, path)
    comp.doc.scheduled.pop()(comp.doc)
    assert [p.NickName for p in comp.Params.Input] == ['pts', 'n']
    scope.update(pts=[3], n=3)
    ghlib.run_script(ghenv, scope, path)
    assert scope['a'] == [3, 3, 3]


def test_run_script_failed_update_is_reported_once():
    install_stub_grasshopper()
    path = make_script(DEMO)
    comp = Component([Param('script')], [Param('out')])
    comp.InstanceGuid = 'guid-fail'

    def broken(side, index):
        raise RuntimeError('no variable params')
    comp.CreateParameter = broken
    ghenv = types.SimpleNamespace(Component=comp)
    scope = {'ghenv': ghenv, 'script': path, 'pts': [1], 'n': 1}
    ghlib.run_script(ghenv, scope)
    comp.doc.scheduled.pop()(comp.doc)
    # next solution: no new update, an error, and the script still runs
    try:
        ghlib.run_script(ghenv, scope)
    except NameError:
        pass
    assert not comp.doc.scheduled
    assert any('could not update the parameters' in m for m in comp.messages)


def test_run_script_without_docstring_keeps_params():
    install_stub_grasshopper()
    path = make_script('#! python3\nb = x + 1\n')
    comp = Component([Param('script'), Param('x')], [Param('out'), Param('b')])
    ghenv = types.SimpleNamespace(Component=comp)
    scope = {'ghenv': ghenv, 'script': path, 'x': 1}
    ghlib.run_script(ghenv, scope)
    assert scope['b'] == 2
    assert [p.NickName for p in comp.Params.Input] == ['script', 'x']


def test_run_script_no_name_lists_scripts():
    install_stub_grasshopper()
    comp = Component([Param('script')], [Param('out')])
    ghlib.run_script(types.SimpleNamespace(Component=comp), {'script': None})
    assert comp.messages and 'duet3d_delta' in comp.messages[0]


if __name__ == '__main__':
    fns = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for f in fns:
        f()
        print('ok ', f.__name__)
    print('{} tests passed'.format(len(fns)))
