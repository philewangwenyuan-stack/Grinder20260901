"""Collect expired, unreferenced Super-LIO scratch directories only."""
import json
import logging
from pathlib import Path
import re
import shutil
import time


def _read(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError("invalid expansion metadata")
    value = json.loads(path.read_bytes())
    if not isinstance(value, dict):
        raise ValueError("invalid expansion record")
    return value


def _protected(folder, mid):
    if (folder/"restore.json").exists() or (folder/"unpublished.json").exists():
        return None
    installed = folder/"installed.json"
    if installed.exists():
        marker = _read(installed)
        if marker.get("trial") and not marker.get("accepted"):
            return None
    draft = _read(folder/"expansion.json")
    if draft["map"] != mid:
        return None
    if draft["state"] == "discarded":
        return set()
    if draft["state"] not in ("stored", "interrupted", "paused", "review"):
        return None
    tests = draft.get("tests", {})
    if not isinstance(draft["parts"], list) or not isinstance(tests, dict):
        return None
    return {*draft["parts"], *tests, *tests.values(), draft.get("segment"),
            draft.get("testFor"), draft.get("job")}


def _owned(path, mid):
    if path.is_symlink() or not path.is_dir() or not re.fullmatch("[0-9a-f]{32}", path.name):
        return False
    if (path/"survey.json").exists():
        return False  # Retain separately supplied survey evidence.
    if (path/"session.json").exists():
        info = _read(path/"session.json")
        return info.get("schema") == 1 and info.get("map_id") == mid and bool(info.get("publication"))
    if (path/"input.json").exists():
        info = _read(path/"input.json")
        return info.get("map") == mid and bool(info.get("parent")) and isinstance(info.get("segments"), list)
    return False


def collect(manager, now=None, limit=16):
    root = Path(manager.store.root)
    if not root.is_dir() or root.is_symlink():
        return 0
    cutoff = (time.time() if now is None else now) - 86400
    count = 0
    for index in root.glob("*/index.json"):
        folder = index.parent
        try:
            if folder.is_symlink():
                continue
            identity = _read(index)["identity"]
            mid = identity["mapId"]
            if (folder != manager.store._directory(mid) or identity != manager.store._identity(mid)
                    or not (folder/"expansion.json").is_file()):
                continue
            protected = _protected(folder, mid)
            if protected is None:
                continue
            for item in folder.iterdir():
                if count >= limit:
                    return count
                if item.name in protected or not _owned(item, mid) or item.stat().st_mtime > cutoff:
                    continue
                if any(p.is_symlink() or p.stat().st_mtime > cutoff for p in item.rglob("*")):
                    continue
                # Recheck under the draft lock. New jobs always get fresh UUIDs,
                # so an unreferenced old directory cannot become a new input.
                with manager.lock:
                    if manager.occupied or manager.worker is not None:
                        return count
                    live = _protected(folder, mid)
                    if live is None or item.name in live or not _owned(item, mid):
                        continue
                    if item.resolve().parent != folder.resolve() or folder.resolve().parent != root.resolve():
                        continue
                shutil.rmtree(item)
                count += 1
        except (OSError, ValueError, KeyError, TypeError):
            logging.warning("Skipped expansion cleanup for %s", folder.name, exc_info=True)
    return count
