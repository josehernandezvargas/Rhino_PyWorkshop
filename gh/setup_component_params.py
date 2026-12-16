#! python3
"""Set up the inputs and outputs of a Script component from a repo script's docstring.

For a component where you pasted a script by hand (e.g. scripts/duet3d_delta.py):
this makes its inputs and outputs from the script's Inputs:/Outputs: docstring,
with List Access where the docstring says "list access" or "list of". Params
that already have the right name keep their wires; `out` is kept.

Use:
    1. Set SCRIPT below (a name in scripts/, e.g. "duet3d_delta", or a .py path).
    2. Select the target Script component(s) on the Grasshopper canvas.
    3. Run this file: from the Rhino Script Editor (green Run button), or paste it
       into a separate Script component with no inputs (it then works on the
       selected components every time it runs; delete it when done).
"""

SCRIPT = "duet3d_delta"

# import sys
# sys.path.append(r"C:\path\to\Rhino_PyWorkshop\libs")

import Grasshopper
from Grasshopper.Kernel import GH_Document

import ghlib
import iolib as io

me = ghenv.Component if "ghenv" in globals() else None
doc = me.OnPingDocument() if me else Grasshopper.Instances.ActiveCanvas.Document
spec = ghlib.parse_script_io(ghlib.resolve_script(SCRIPT))
targets = [
    obj for obj in doc.SelectedObjects()
    if obj is not me and hasattr(obj, "CreateParameter") and hasattr(obj, "Params")
]
todo = [c for c in targets if not ghlib.params_in_sync(c, spec, loader_input=False)]


def apply(_doc=None):
    for comp in todo:
        try:
            ghlib.sync_params(comp, spec, loader_input=False)
            print("{}: {} inputs, {} outputs".format(
                comp.NickName, comp.Params.Input.Count, comp.Params.Output.Count))
        except Exception as exc:
            io.report_issue("{}: {}".format(comp.NickName, exc), "error", me)
        comp.ExpireSolution(False)
    if not me:
        Grasshopper.Instances.ActiveCanvas.Refresh()


if not targets:
    io.report_issue("Select the Script component(s) to set up first.", "warning", me)
elif not todo:
    io.report_issue("Selected components already match " + SCRIPT, "remark", me)
elif me:
    # params cannot change during a solution: do it right after this one
    doc.ScheduleSolution(1, GH_Document.GH_ScheduleDelegate(apply))
else:
    apply()
    doc.NewSolution(False)
