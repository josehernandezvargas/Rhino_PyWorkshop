#! python3
"""Repo Script: one Grasshopper component that runs any script in scripts/.

One-time setup (then reuse it for every script, no more pasting):
    1. Put a Rhino 8 Script component (Python 3) on a canvas.
    2. Paste this file into it.
    3. Rename its input `x` to `script`. The other inputs and outputs are
       made (and the default ones removed) for you on the first run.
    4. File > Create User Object... name "Repo Script", category of your choice.
       It is then in the toolbar like any other component.

Use:
    Connect a Panel with a script name to `script`, e.g. `duet3d_delta`, or
    `krl/krl_save`, or a full path to a .py file. The component reads the
    script's Inputs:/Outputs: docstring, makes the matching inputs and outputs
    (list access where the docstring says so), and runs the script straight
    from the repo. Change the name to switch scripts.

    When the repo changes, the next solution runs the new code. When a script's
    docstring gains or loses an input, the component updates its params (wires
    of params that keep their name are kept). After editing a file in libs/,
    restart Rhino (or reset the script engine) as before.

If `import ghlib` fails, libs/ is not on the Python 3 search path: add it in
the Script Editor (Tools > Options > Python 3 > module search paths), or
uncomment the two lines below and put your repo path in them.
"""

# import sys
# sys.path.append(r"C:\path\to\Rhino_PyWorkshop\libs")

import ghlib

ghlib.run_script(ghenv, globals())
