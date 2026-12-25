"""Stable identity for immutable Super-LIO map bundles."""

import hashlib
import json
from functools import lru_cache
import os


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


def _signature(root):
    files = []
    for name in ASSET_FILES + ("map_info.json",):
        try:
            st = os.stat(os.path.join(root, name))
        except FileNotFoundError:
            if name != "map_info.json":
                raise RuntimeError("map asset missing: " + name)
            files.append(None)
        else:
            files.append((st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns))
    return tuple(files)


@lru_cache(maxsize=128)
def _verified(root, signature):
    revision = compute_map_asset_revision(root)
    if signature[-1] is not None:
        with open(os.path.join(root, "map_info.json"), encoding="utf-8") as stream:
            manifest = json.load(stream)
        if not isinstance(manifest, dict):
            raise ValueError("地图清单格式无效")
        expected = str(manifest.get("assetRevision") or "").strip().lower()
        if expected and expected != revision:
            raise ValueError("地图清单与实际底图不一致")
    if _signature(root) != signature:
        raise ValueError("地图核验期间文件已变化")
    return revision


def get_or_compute_map_asset_revision(bundle_dir):
    """Cache a measured digest, never a manifest assertion."""
    root = os.path.realpath(str(bundle_dir))
    return _verified(root, _signature(root))


def validate_pcd(path):
    if not os.path.isfile(path) or os.path.getsize(path) <= 0:
        raise RuntimeError("PCD is missing or empty: {}".format(path))
    points = 0
    with open(path, "rb") as handle:
        for _ in range(80):
            line = handle.readline(4096)
            if not line:
                break
            text = line.decode("ascii", errors="ignore").strip()
            if text.upper().startswith("POINTS "):
                try:
                    points = int(text.split(None, 1)[1])
                except Exception:
                    points = 0
            if text.upper().startswith("DATA "):
                break
    if points <= 0:
        raise RuntimeError("PCD contains no valid points: {}".format(path))

def validate_grid(yaml_path, image_path):
    if not os.path.isfile(yaml_path) or os.path.getsize(yaml_path) <= 0:
        raise RuntimeError("map YAML is missing or empty: {}".format(yaml_path))
    if not os.path.isfile(image_path) or os.path.getsize(image_path) <= 0:
        raise RuntimeError("map image is missing or empty: {}".format(image_path))
    from .map_grid_utils import read_grid_yaml
    try:
        read_grid_yaml(yaml_path, required_image="map.pgm")
    except ValueError as error:
        raise RuntimeError("invalid grid geometry: {}".format(error)) from error
