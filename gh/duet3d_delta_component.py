#! python3
"""Duet3D delta exporter as a Grasshopper component, run from the repo.

Same as the Repo Script component (gh/repo_script_loader.py) pinned to
scripts/duet3d_delta.py: no `script` input, and its 25 inputs and 6 outputs
are made from that script's docstring on the first run.

One-time setup:
    1. Put a Rhino 8 Script component (Python 3) on a canvas.
    2. Paste this file into it. The inputs and outputs appear on the first run
       (the default x, y and a are removed; `out` is kept).
    3. Optional: File > Create User Object... name "Duet3D delta".

For another script, copy this file and change the name below.
"""

# import sys
# sys.path.append(r"C:\path\to\Rhino_PyWorkshop\libs")

import ghlib

ghlib.run_script(ghenv, globals(), "duet3d_delta")
