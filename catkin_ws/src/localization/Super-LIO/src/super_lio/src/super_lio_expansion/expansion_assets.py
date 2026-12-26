"""Offline only. Candidate files use non-runtime names to prevent accidental activation."""
import math

import cv2
import numpy as np
import yaml

from .expansion_record import require
from . import expansion_backend as backend


class Cloud:
    """Read PCL binary rows and preserve every original field, including padding."""
    def __init__(self, path):
        self.lines = []
        header = {}
        with path.open("rb") as src:
            while "DATA" not in header:
                line = src.readline(4096)
                require(line and len(self.lines) < 64, "bad_header")
                self.lines.append(line)
                fields = line.decode("ascii").split()
                if fields and not fields[0].startswith("#"):
                    header[fields[0]] = fields[1:]
            count = int(header["POINTS"][0])
            require(header["DATA"] == ["binary"] and header["HEIGHT"] == ["1"]
                    and int(header["WIDTH"][0]) == count and 30 <= count <= 5000000,
                    "unsupported_pcd")
            offset = 0
            xyz = {}
            for name, size, kind, repeat in zip(header["FIELDS"], header["SIZE"],
                                                header["TYPE"], header["COUNT"]):
                if name in ("x", "y", "z"):
                    require((kind, size, repeat) == ("F", "4", "1"), "unsupported_xyz")
                    xyz[name] = offset
                offset += int(size)*int(repeat)
            require(12 <= offset <= 256 and path.stat().st_size-src.tell() == offset*count,
                    "invalid_pcd_size")
            dtype = np.dtype(dict(names=list("xyz"), formats=["<f4"]*3,
                                  offsets=[xyz[k] for k in "xyz"], itemsize=offset))
            self.rows = np.memmap(path, mode="r", offset=src.tell(), dtype=dtype, shape=(count,))
        self.points = np.column_stack([self.rows[k] for k in "xyz"])
        require(np.isfinite(self.points).all(), "nonfinite_pcd")

    def extend(self, path, delta):
        extra = np.zeros(len(delta), dtype=self.rows.dtype)
        for i, key in enumerate("xyz"):
            extra[key] = delta[:, i]
        with path.open("xb") as out:
            for line in self.lines:
                key = line.split()[:1]
                if key and key[0] in (b"POINTS", b"WIDTH"):
                    line = b"%s %d\n" % (key[0], len(self.rows)+len(extra))
                out.write(line)
            self.rows.tofile(out)
            extra.tofile(out)
        # Check the actual stored bytes, including fields not used for matching.
        result = Cloud(path)
        require(len(result.rows) == len(self.rows) + len(extra), "preview_size")
        for start in range(0, len(self.rows), 16384):
            stop = min(start+16384, len(self.rows))
            require(result.rows[start:stop].tobytes() == self.rows[start:stop].tobytes(),
                    "parent_rows_changed")


def extend_grid(root, output, delta):
    spec = yaml.safe_load((root/"map.yaml").read_text())
    old = cv2.imread(str(root/"map.pgm"), cv2.IMREAD_GRAYSCALE)
    res = float(spec["resolution"])
    x, y, yaw = map(float, spec["origin"])
    require(old is not None and .001 <= res <= 1 and int(spec.get("negate", 0)) == 0
            and np.isfinite([x, y, yaw]).all(), "unsupported_grid")
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s], [s, c]])
    if backend.native:
        h, w = old.shape
        grid, left, bottom, conflicts, occupied = backend.native.extend(
            old[::-1].copy(), delta, np.array([x, y, yaw]), res)
        lo = np.array([left, bottom], dtype=np.int64)
    else:
        coords = (delta[:, :2] - [x, y]) @ rot / res
        require(np.isfinite(coords).all() and np.max(abs(coords)) < 1000000, "grid_bounds")
        cells = np.unique(np.floor(coords).astype(int), axis=0)
        h, w = old.shape
        lo = np.minimum([0, 0], cells.min(axis=0))
        width, height = np.maximum([w, h], cells.max(axis=0)+1) - lo
        require(int(width)*int(height) <= 64000000, "grid_budget")
        grid = np.full((height, width), 205, np.uint8)
        grid[-lo[1]:h-lo[1], -lo[0]:w-lo[0]] = old[::-1]
        col, row = (cells-lo).T
        # Preserve even old unknown cells. Never infer navigable space from endpoints.
        outside = ((cells[:, 0] < 0) | (cells[:, 1] < 0) |
                   (cells[:, 0] >= w) | (cells[:, 1] >= h))
        conflicts = int(np.sum((~outside) & (grid[row, col] > 205)))
        grid[row[outside], col[outside]] = 0
        occupied = int(outside.sum())
    spec["origin"] = [*([x, y]+rot @ (lo*res)).tolist(), yaw]
    spec["image"] = "preview.pgm"
    require(cv2.imwrite(str(output/spec["image"]), grid[::-1]), "image_write")
    (output/"preview.yaml").write_text(yaml.safe_dump(spec, default_flow_style=None))
    saved = cv2.imread(str(output/spec["image"]), cv2.IMREAD_GRAYSCALE)
    require(saved is not None and np.array_equal(
        saved[::-1][-lo[1]:h-lo[1], -lo[0]:w-lo[0]], old[::-1]), "parent_grid_changed")
    require(np.allclose(spec["origin"][:2] - rot @ (lo*res), [x, y], atol=1e-9, rtol=0),
            "grid_frame_changed")
    return dict(offset=(-lo).tolist(), conflicts=conflicts, occupied_added=occupied)
