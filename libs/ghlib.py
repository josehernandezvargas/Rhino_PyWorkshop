"""Run repo scripts from one reusable Grasshopper component.

The "Repo Script" loader is a Rhino 8 Script component whose whole code is:

    #! python3
    import ghlib
    ghlib.run_script(ghenv, globals())

It has one input of its own, ``script`` (a name such as ``"duet3d_delta"``, a
path relative to ``scripts/`` such as ``"krl/krl_save"``, or an absolute
``.py`` path). ``run_script`` reads the ``Inputs:`` and ``Outputs:`` sections of
that script's docstring, adds or removes the component's inputs and outputs to
match them (list access where the docstring says "list access" or "list of",
tree access where it says "tree access"), then runs the file straight from the
repo with the input values as globals and copies the outputs back. Editing the
script in the repo updates every canvas that uses it: nothing is pasted.

A component pinned to one script (no ``script`` input, e.g. the Duet3D
exporter in ``gh/duet3d_delta_component.py``) passes the name instead:

    ghlib.run_script(ghenv, globals(), "duet3d_delta")

Docstring format the parser understands (the one the scripts already use)::

    Inputs:
        toolpath: toolpath curves in print order (Curve, list access).
        nozzle: nozzle size in mm (float).
            Continuation lines are indented further.
        a, b, c: several names can share one description.
    Output:
        preview: polyline through all printed points.

Header variants accepted: ``Input``/``Inputs``/``Output``/``Outputs``, with or
without a colon, with a prefix (``Required inputs``, ``Optional inputs``) or a
suffix (``Inputs (expected as script globals):``), indented or not. Entries may
start with ``- `` (bullet style). A section ends at the next header, at a line
indented less than its entries, or at a blank line not followed by an entry.

The parser (``parse_script_io`` and helpers) is pure Python and tested headless
in ``tests/test_ghlib.py``; ``Grasshopper`` is only imported inside the
functions that change the component.
"""

from __future__ import annotations

import ast
import re
from pathlib import Path
from typing import Any

import iolib as io

LOADER_INPUT = "script"
# Rhino 8 Script component outputs that are never removed (stdout capture).
KEEP_OUTPUTS = ("out",)

REPO_DIR = Path(__file__).resolve().parent.parent
SCRIPTS_DIR = REPO_DIR / "scripts"

_HEADER_RE = re.compile(
    r"^(?P<indent>\s*)(?:(?:required|optional|component)\s+)?(?P<kind>inputs?|outputs?)"
    r"\s*(?:\(.*\))?\s*:?\s*$",
    re.IGNORECASE,
)
# "name: text", "- name: text", "a, b: text", "name (type): text",
# "* **name** *(type)* : text"
_ENTRY_RE = re.compile(
    r"^(?P<indent>\s*)(?:[-*]\s+)?(?:\*\*)?"
    r"(?P<names>[A-Za-z_]\w*(?:\s*,\s*[A-Za-z_]\w*)*)(?:\*\*)?"
    r"\s*(?:\*?\((?P<type>[^)]*)\)\*?)?\s*:\s*(?P<text>.*)$"
)
_UNDERLINE_RE = re.compile(r"^\s*[-=~]{3,}\s*$")
# column header of a table section: "Name  Type  Access  Unit  Description"
_TABLE_RE = re.compile(r"^\s*name\s{2,}", re.IGNORECASE)


# ---------------------------------------------------------------------------
# Docstring parsing (pure Python)
# ---------------------------------------------------------------------------

def _indent(line: str) -> int:
    return len(line) - len(line.lstrip())


def access_from_text(text: str) -> str:
    """Grasshopper access ("item", "list" or "tree") read from a description."""
    low = " ".join(text.lower().split())
    if re.search(r"\btree access\b|^tree\b", low):
        return "tree"
    if "item access" in low:
        return "item"
    if re.search(r"\blist access\b|\blist of\b|^list\b", low):
        return "list"
    return "item"


def _parse_table(lines: list[str], start: int, header: str):
    """Entries of a table section whose column header line is ``header``.

    Returns ``(entries, next_index)``. Rows start at the Name column; lines
    indented past it continue the row above.
    """
    low = header.lower()
    name_col = _indent(header)
    access_col = low.find("access")
    desc_col = low.find("description")
    entries: list[dict[str, str]] = []
    i = start
    while i < len(lines):
        line = lines[i]
        if not line.strip() or _HEADER_RE.match(line):
            break
        if _indent(line) == name_col:
            name = line.split()[0]
            if not re.match(r"^[A-Za-z_]\w*$", name):
                break
            access = ""
            if access_col >= 0:
                words = line[access_col:].split()
                access = words[0].lower() if words else ""
            text = line[desc_col:].strip() if desc_col >= 0 else line[len(name) + name_col:].strip()
            entries.append({"name": name, "description": text,
                            "access": access if access in ("item", "list", "tree") else ""})
        elif entries:
            entries[-1]["description"] += " " + line.strip()
        i += 1
    return entries, i


def parse_docstring_io(doc: str | None) -> dict[str, list[dict[str, str]]]:
    """Inputs and outputs listed in a script docstring.

    Returns ``{"inputs": [...], "outputs": [...]}``; each entry is a dict with
    ``name``, ``description`` and ``access`` ("item", "list" or "tree"). Names
    keep their docstring order; a name listed twice is kept once (first one).
    """
    result: dict[str, list[dict[str, str]]] = {"inputs": [], "outputs": []}
    if not doc:
        return result
    lines = doc.expandtabs(4).splitlines()
    seen: dict[str, set[str]] = {"inputs": set(), "outputs": set()}

    def add(section, name, text, access=""):
        if name in seen[section]:
            return None
        seen[section].add(name)
        item = {"name": name, "description": text, "access": access}
        result[section].append(item)
        return item

    section = None
    header_indent = 0
    entry_indent = None
    current: list[dict[str, str]] = []
    i = 0
    while i < len(lines):
        line = lines[i]
        header = _HEADER_RE.match(line)
        if header:
            kind = header.group("kind").lower()
            section = "inputs" if kind.startswith("input") else "outputs"
            header_indent = len(header.group("indent"))
            entry_indent = None
            current = []
            i += 1
            if i < len(lines) and _UNDERLINE_RE.match(lines[i]):
                i += 1
            if i < len(lines) and _TABLE_RE.match(lines[i]):
                entries, i = _parse_table(lines, i + 1, lines[i])
                for e in entries:
                    add(section, e["name"], e["description"], e["access"])
                section = None
            continue
        if section is None:
            i += 1
            continue
        if not line.strip():
            # blank line: the section goes on only if another entry follows
            j = i + 1
            while j < len(lines) and not lines[j].strip():
                j += 1
            nxt = lines[j] if j < len(lines) else ""
            if not (_ENTRY_RE.match(nxt) and entry_indent is not None
                    and _indent(nxt) == entry_indent):
                section = None
            i = j
            continue
        ind = _indent(line)
        entry = _ENTRY_RE.match(line)
        if entry_indent is None:
            if entry and ind >= header_indent:
                entry_indent = ind
            else:
                section = None
                continue
        if entry and ind == entry_indent:
            text = entry.group("text").strip()
            if entry.group("type"):
                text = "({}) {}".format(entry.group("type").strip(), text)
            current = []
            for name in re.split(r"\s*,\s*", entry.group("names").strip()):
                item = add(section, name, text)
                if item is not None:
                    current.append(item)
        elif ind > entry_indent:
            for item in current:
                item["description"] = (item["description"] + " " + line.strip()).strip()
        else:
            section = None
            continue  # read this line again: it may start another section
        i += 1
    for items in result.values():
        for item in items:
            if not item["access"]:
                text = item["description"].replace("(", " ").replace(")", " ")
                item["access"] = access_from_text(text)
    return result


def resolve_script(name: Any, scripts_dir: str | Path | None = None) -> Path:
    """Path of a repo script from a component input.

    Accepts ``"duet3d_delta"``, ``"duet3d_delta.py"``, ``"krl/krl_save"`` (relative
    to ``scripts/``) or an absolute path. Raises ``FileNotFoundError``.
    """
    text = str(name or "").strip().strip('"')
    if not text:
        raise FileNotFoundError("no script name given")
    base = Path(scripts_dir) if scripts_dir else SCRIPTS_DIR
    path = Path(text)
    if path.suffix.lower() != ".py":
        path = path.with_name(path.name + ".py")
    candidates = [path] if path.is_absolute() else [base / path]
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    raise FileNotFoundError(
        f"script '{text}' not found in {base}. Available: {', '.join(list_scripts(base))}"
    )


def list_scripts(scripts_dir: str | Path | None = None) -> list[str]:
    """Names accepted by ``resolve_script``, e.g. ``["adaptive_slicing", "krl/krl_save"]``."""
    base = Path(scripts_dir) if scripts_dir else SCRIPTS_DIR
    return sorted(
        p.relative_to(base).with_suffix("").as_posix()
        for p in base.rglob("*.py")
        if not p.name.startswith("_")
    )


def parse_script_io(path: str | Path) -> dict[str, list[dict[str, str]]]:
    """``parse_docstring_io`` of a script file's module docstring."""
    source = Path(path).read_text(encoding="utf-8")
    return parse_docstring_io(ast.get_docstring(ast.parse(source)))


# ---------------------------------------------------------------------------
# Grasshopper side (Rhino 8 Script component)
# ---------------------------------------------------------------------------

def _gh_access(access: str):
    from Grasshopper.Kernel import GH_ParamAccess

    return {"list": GH_ParamAccess.list, "tree": GH_ParamAccess.tree}.get(
        access, GH_ParamAccess.item
    )


def _access_name(param) -> str:
    """ "item", "list" or "tree" of a GH param (str() of the enum may be qualified)."""
    return str(param.Access).split(".")[-1].lower()


def _wanted(spec: dict, side: str, loader_input: bool = True) -> list[dict[str, str]]:
    if side == "input":
        loader = {"name": LOADER_INPUT, "description": "Repo script to run.", "access": "item"}
        inputs = [i for i in spec["inputs"] if i["name"] != LOADER_INPUT or not loader_input]
        return ([loader] if loader_input else []) + inputs
    return [o for o in spec["outputs"] if o["name"] not in KEEP_OUTPUTS]


def params_in_sync(component, spec: dict, loader_input: bool = True) -> bool:
    """True when the component's inputs/outputs already match ``spec``."""
    inputs = [(p.NickName, _access_name(p)) for p in component.Params.Input]
    want_in = [(w["name"], w["access"]) for w in _wanted(spec, "input", loader_input)]
    outputs = [p.NickName for p in component.Params.Output if p.NickName not in KEEP_OUTPUTS]
    want_out = [w["name"] for w in _wanted(spec, "output")]
    return inputs == want_in and outputs == want_out


def sync_params(component, spec: dict, loader_input: bool = True) -> None:
    """Add, remove and reorder the component's params to match ``spec``.

    Params that keep their name (and access) keep their wires. Must not run
    inside SolveInstance: ``run_script`` schedules it.
    """
    from Grasshopper.Kernel import GH_ParameterSide

    params = component.Params
    for side, plist, gh_side in (
        ("input", params.Input, GH_ParameterSide.Input),
        ("output", params.Output, GH_ParameterSide.Output),
    ):
        wanted = _wanted(spec, side, loader_input)
        names = {w["name"]: w for w in wanted}
        # remove params that are not wanted (access changes are made in place)
        for p in list(plist):
            if side == "output" and p.NickName in KEEP_OUTPUTS:
                continue
            if p.NickName not in names:
                if side == "input":
                    params.UnregisterInputParameter(p, True)
                else:
                    params.UnregisterOutputParameter(p, True)
        # add the missing ones, in docstring order
        for w in wanted:
            existing = [p for p in plist if p.NickName == w["name"]]
            if existing:
                p = existing[0]
            else:
                p = component.CreateParameter(gh_side, plist.Count)
                p.Name = w["name"]
                p.NickName = w["name"]
                if side == "input":
                    params.RegisterInputParam(p)
                else:
                    params.RegisterOutputParam(p)
            p.Description = w["description"]
            if side == "input":
                p.Access = _gh_access(w["access"])
                p.Optional = True
        # reorder (wires are kept): kept outputs such as "out" first, then docstring order
        order = [w["name"] for w in wanted]
        current = list(plist)
        ranked = sorted(current, key=lambda p: order.index(p.NickName) if p.NickName in order else -1)
        if [p.NickName for p in ranked] != [p.NickName for p in current]:
            plist.Clear()
            for p in ranked:
                plist.Add(p)
    params.OnParametersChanged()
    component.VariableParameterMaintenance()


# component id -> (script path, error) of a param update that failed, so that
# it is reported instead of being retried on every solution
_SYNC_ERRORS: dict[str, tuple[str, str]] = {}


def _schedule_sync(component, spec: dict, path: Path, loader_input: bool) -> None:
    from Grasshopper.Kernel import GH_Document

    doc = component.OnPingDocument()
    key = str(component.InstanceGuid)

    def callback(_doc):
        try:
            sync_params(component, spec, loader_input)
            _SYNC_ERRORS.pop(key, None)
        except Exception as exc:  # report, never crash the canvas
            _SYNC_ERRORS[key] = (str(path), f"{type(exc).__name__}: {exc}")
        component.ExpireSolution(False)

    if doc is None:
        return
    doc.ScheduleSolution(1, GH_Document.GH_ScheduleDelegate(callback))


def run_script(ghenv, scope: dict, script: str | None = None) -> None:
    """Body of the Repo Script loader component (see the module docstring).

    ``scope`` is the loader's ``globals()``: it holds the input values on the
    way in and receives the outputs on the way out. With ``script`` given the
    component is pinned to that script and has no ``script`` input, e.g.
    ``ghlib.run_script(ghenv, globals(), "duet3d_delta")``.
    """
    component = ghenv.Component
    loader_input = script is None
    name = scope.get(LOADER_INPUT) if loader_input else script
    if not name:
        io.report_issue(
            "Set 'script' to a repo script name. Available: " + ", ".join(list_scripts()),
            "warning",
            component,
        )
        return
    path = resolve_script(name)
    spec = parse_script_io(path)
    if not spec["inputs"] and not spec["outputs"]:
        # no docstring to build from: keep the params made by hand
        io.report_issue(
            f"{path.name} has no Inputs:/Outputs: docstring, so the params are not "
            "updated: add them by hand, or add the docstring sections.",
            "remark",
            component,
        )
    elif not params_in_sync(component, spec, loader_input):
        failed = _SYNC_ERRORS.get(str(component.InstanceGuid))
        if failed and failed[0] == str(path):
            io.report_issue(
                f"could not update the parameters ({failed[1]}); add them by hand.",
                "error",
                component,
            )
        else:
            component.Message = "updating..."
            _schedule_sync(component, spec, path, loader_input)
            return

    component.Message = path.stem  # the script may set its own
    namespace = dict(scope)
    namespace["__file__"] = str(path)
    namespace["__name__"] = "__main__"
    code = compile(path.read_text(encoding="utf-8"), str(path), "exec")
    exec(code, namespace)
    for p in component.Params.Output:
        if p.NickName not in KEEP_OUTPUTS:
            scope[p.NickName] = namespace.get(p.NickName)
