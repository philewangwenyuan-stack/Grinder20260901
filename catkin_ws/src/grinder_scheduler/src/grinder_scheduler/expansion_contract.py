"""Byte identities and durable worker files shared with the map publisher."""
import hashlib
import json
import os
from pathlib import Path
import tempfile


ASSET_FILES = ("loc_map.pcd", "plan_map.pcd", "map.yaml", "map.pgm")


def compute_map_asset_revision(bundle_dir):
    """Return a SHA-256 revision over the bundle's immutable runtime assets."""
    digest = hashlib.sha256()
    root = os.path.abspath(str(bundle_dir))
    for filename in ASSET_FILES:
        path = os.path.join(root, filename)
        if not os.path.isfile(path):
            raise RuntimeError("map asset missing: {}".format(path))
        digest.update(filename.encode("ascii"))
        digest.update(b"\0")
        with open(path, "rb") as handle:
            while True:
                chunk = handle.read(1024 * 1024)
                if not chunk:
                    break
                digest.update(chunk)
    return digest.hexdigest()


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def _digest(value):
    return hashlib.sha256(_canonical(value)).hexdigest()


def _sync(directory):
    fd = os.open(str(directory), os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _atomic_json(path, value):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as handle:
        tmp = Path(handle.name)
        try:
            handle.write(_canonical(value))
            handle.flush()
            os.fsync(handle.fileno())
            handle.close()
            os.replace(tmp, path)
            _sync(path.parent)
        finally:
            tmp.unlink(missing_ok=True)
