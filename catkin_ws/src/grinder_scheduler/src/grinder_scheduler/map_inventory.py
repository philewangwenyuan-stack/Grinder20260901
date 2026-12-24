"""Read-only inventory of an offline state copy and its relocated bundle root."""
import argparse
import hashlib
import json
from pathlib import Path
import re

from grinder_scheduler.map_asset_revision import ASSET_FILES, compute_map_asset_revision


def inventory(state, bundles):
    state, bundles = Path(state).resolve(strict=True), Path(bundles).resolve(strict=True)
    checksums = {}

    def read(root, relative):
        path = root / relative
        if root not in path.resolve().parents:
            raise ValueError("state path outside copy")
        try:
            raw = path.read_bytes()
        except FileNotFoundError:
            return {}
        checksums[str(relative)] = hashlib.sha256(raw).hexdigest()
        return json.loads(raw)

    maps = read(state, "map_registry.json").get("map_registry", {})
    tasks = read(state, "task_registry.json")
    times = read(state, "work_time_statistics.json")
    drafts = read(bundles, ".map-edit-drafts.json").get("items", {})
    rows = []
    for key, record in maps.items():
        map_id = str(record.get("map_id") or key)
        # Absolute paths in the copy may still name the production installation.
        folder = Path(str(record.get("bundle_dir") or "")).name
        bundle = bundles / folder
        revision = None
        missing = list(ASSET_FILES)
        if folder and bundle.resolve().parent == bundles and not bundle.is_symlink():
            missing = [f for f in ASSET_FILES if (bundle / f).is_symlink()
                       or not (bundle / f).is_file() or not (bundle / f).stat().st_size]
            if not missing:
                revision = compute_map_asset_revision(bundle)
            read(bundles, Path(folder) / "map_info.json")
        safe = (re.sub(r"[^0-9A-Za-z._-]", "_", map_id).strip("._") or "LIVE_MAP")[:96]
        overlay = read(state, Path("map_states") / safe / "map_overlay_state.json")
        work = overlay.get("regions", {}).get("work_regions")
        cad = read(state, Path("drawing_layers") / (hashlib.sha256(map_id.encode()).hexdigest() + ".json"))
        rows.append(dict(mapId=map_id, missing=missing, assetRevision=revision,
                         mismatch=bool(revision and record.get("map_revision") and record["map_revision"] != revision),
                         workRegionCount=None if work is None else len(work), drawingPresent=bool(cad)))
    executions = tasks.get("task_executions", [])
    executed = {r.get("map_id") for r in executions}
    return dict(maps=rows, bindingOnly=sorted(set(tasks.get("map_tasks", {})) - executed),
                executionCount=len(executions), snapshotCount=sum(bool(r.get("raw_map_snapshot")) for r in executions),
                drafts=sorted(k for k, v in drafts.items() if v.get("state") != "published"),
                totalWorkMs=times.get("total_work_ms"), metadataSha256=checksums)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("state")
    parser.add_argument("bundles")
    args = parser.parse_args()
    print(json.dumps(inventory(args.state, args.bundles), ensure_ascii=False, sort_keys=True, indent=2))
