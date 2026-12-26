"""One compute backend per worker. Never switch implementations mid-candidate."""
import os
import numpy as np

mode = os.environ.get("GRINDER_EXPANSION_BACKEND", "auto").strip().lower()
if mode not in ("auto", "cpp", "python"):
    raise ValueError("invalid GRINDER_EXPANSION_BACKEND")
native = None
if mode != "python":
    try:
        import _grinder_expansion as native
    except ModuleNotFoundError as exc:
        if mode == "cpp" or exc.name != "_grinder_expansion":
            raise
    if native is not None and getattr(native, "API", None) != 1:
        raise ImportError("incompatible _grinder_expansion extension")

name = "cpp" if native else "python"


def world(points, pose):
    if native:
        return native.world(points, pose)
    return points @ pose[:, :3].T + pose[:, 3]


def merge(parts):
    if native:
        return native.merge(parts)
    points = np.concatenate(parts)
    _, indices = np.unique(np.floor(points/.08), axis=0, return_index=True)
    return points[np.sort(indices)]

