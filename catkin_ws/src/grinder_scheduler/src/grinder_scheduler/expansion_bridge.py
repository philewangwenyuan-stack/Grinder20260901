"""Find the installed Super-LIO package or its sibling in a source checkout."""
from importlib import import_module
from importlib.util import find_spec
from pathlib import Path
import runpy
import sys


if find_spec("super_lio_expansion") is None:
    source = Path(__file__).resolve().parents[3] / "localization/Super-LIO/src/super_lio/src"
    if (source / "super_lio_expansion/__init__.py").is_file():
        sys.path.append(str(source))

from super_lio_expansion import contract


def forward(name, module):
    target = "super_lio_expansion." + module
    if name == "__main__":
        runpy.run_module(target, run_name=name)
    else:
        sys.modules[name] = import_module(target)
