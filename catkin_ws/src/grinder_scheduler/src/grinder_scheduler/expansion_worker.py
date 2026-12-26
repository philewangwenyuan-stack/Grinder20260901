"""Resolve only catkin-installed executables. Never fall back to a script."""
import os
from pathlib import Path


def executable(kind):
    if kind not in ("record", "candidate"):
        raise ValueError("invalid_worker")
    for prefix in os.environ.get("CMAKE_PREFIX_PATH", "").split(os.pathsep):
        if not prefix or not os.path.isabs(prefix):
            continue
        path = Path(prefix)/"lib"/"super_lio"/("super_lio_expansion_"+kind)
        if path.is_file() and os.access(path, os.X_OK):
            return str(path)
    raise RuntimeError("missing_expansion_worker")
