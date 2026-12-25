"""Offline restore request, replayed before the scheduler opens any map readers."""
import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import time

from grinder_scheduler.map_asset_revision import ASSET_FILES, compute_map_asset_revision
from grinder_scheduler.map_publications import MapPublicationStore, _atomic_json, _sync, _digest


def schedule(store, mid, pid, expected_seq, operation, *, before_write=None):
    head, _, _ = store.resolve(mid,pid)
    current = store._index(mid)["head"]
    if not store.enabled or head.get("deleted") or not operation.strip():
        raise ValueError("not a restorable publication")
    directory = store._directory(mid)
    intent = dict(store._identity(mid), target=pid, expected=expected_seq, operation=operation)
    path = directory/"restore.json"
    if path.exists():
        if json.loads(path.read_bytes()) != intent:
            raise ValueError("another restore already pending")
        return
    if current["publishSeq"] != expected_seq or store.lookup(mid,operation):
        raise ValueError("stale restore or duplicate operation")
    if before_write is not None:
        before_write()
    _atomic_json(path,intent)


def _replace_file(path, source):
    path.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent,delete=False) as dest:
        try:
            if isinstance(source,bytes):
                dest.write(source)
            else:
                with source.open("rb") as src:
                    shutil.copyfileobj(src,dest,1024*1024)
            dest.flush()
            os.fsync(dest.fileno())
            dest.close()
            os.replace(dest.name,path)
            _sync(path.parent)
        finally:
            Path(dest.name).unlink(missing_ok=True)


def qualified(result):
    # Experimental S6 reports are review-only. Never infer qualification from
    # occupied cell count, a configuration flag or a successful process exit.
    evidence = result.get("evidence") or {}
    segments = result.get("segments") or []
    try:
        checks = evidence["checks"]
        seams = evidence["seams"]
        if (not 1 <= len(segments) <= 8 or len(set(segments)) != len(segments)
                or len({c["session"] for c in checks}) != len(segments)
                or [c["source"] for c in checks] != segments
                or not all(re.fullmatch("[0-9a-f]{64}", x) for x in
                           [evidence["calibration"], *segments, *(c[k] for c in checks for k in ("survey","session"))])
                or any(not (0 <= c["max_error"] <= .05 and 0 <= c["worst_rms"] <= .06) for c in checks)
                or any(len(pair) != 2 or not all(0 <= e <= .08 for e in pair) for pair in seams)):
            return False
    except (KeyError, TypeError, ValueError):
        return False
    automatic = result.get("automatic") is True
    if automatic and not all(type(c.get("support")) in (int,float) and .90 <= c["support"] <= 1 for c in checks):
        return False
    return (isinstance(evidence, dict) and evidence.get("policy") == (
            "independent-r6.1" if automatic else "fixed-base-r3.1")
            and len(evidence.get("checks", [])) == len(segments)
            and len(evidence.get("seams", [])) == len(segments)*(len(segments)-1)//2
            and result.get("publishable") is True and result.get("state") == "qualified"
            and bool(result.get("segments")) and result.get("fixed_frame_verified") is True
            and result.get("localization_verified") is True and (automatic or result.get("controls_verified") is True)
            and (len(result["segments"]) == 1 or result.get("cross_segment_verified") is True))


def prepare_expansion(store, intent):
    mid = intent["mapId"]
    job = intent["expansion"]
    if not re.fullmatch("[0-9a-f]{32}", job):
        raise ValueError("invalid expansion job")
    root = store._directory(mid)/job
    result = json.loads((root/"result.json").read_bytes())
    layers = json.loads((root/"layers.json").read_bytes())
    head, _, parent = store.resolve(mid, intent["target"])
    if (not qualified(result) or _digest(result) != intent["candidate"] or result["map"] != mid
            or result["parent"] != head["publicationId"] or result["base"] != head["assetRevision"]
            or result["yaw"] != 0 or result["grid"]["conflicts"] or not result["grid"]["occupied_added"]
            or result["layers"] != _digest(layers) or layers["regions"] != parent["regions"]
            or layers["alignment"] != parent["alignment"]
            or compute_map_asset_revision(root/"bundle") != result["asset"]):
        raise ValueError("changed expansion candidate")
    # Drawing inheritance was geometry-checked in the candidate worker and
    # explicitly acknowledged together with the retained crop.
    drawing = layers["drawing"]
    if drawing.get("info"):
        info = drawing["info"]
        if info["status"] != 2 or info["binding"]["map_revision"] != result["asset"]:
            raise ValueError("invalid CAD binding")
        info.update(status=1, stale_reason="", version=head["drawingLayerVersion"]+1)
    planning = dict(layers, regions={k:v for k,v in layers["regions"].items() if k!="work_regions"})
    return (dict(head, assetRevision=result["asset"], planningRevision=_digest([result["asset"], planning]),
                 drawingLayerVersion=drawing.get("info",{}).get("version",0)),
            root/"bundle", layers)


def check_installation(assets, layers):
    from .map_asset_revision import validate_grid, validate_pcd
    from .map_grid_utils import SavedMapCache, read_grid_yaml
    import io
    import numpy as np
    for filename in ("loc_map.pcd","plan_map.pcd"):
        validate_pcd(assets/filename)
    validate_grid(assets/"map.yaml", assets/"map.pgm")
    raster = SavedMapCache().load("install", str(assets/"map.yaml"), str(assets/"map.pgm"), read_grid_yaml)
    if layers["overlay"]:
        overlay = np.load(io.BytesIO(base64.b64decode(layers["overlay"], validate=True)), allow_pickle=False)
        if overlay.dtype != np.int16 or overlay.shape != raster.image.shape:
            raise ValueError("overlay does not match installed map")
    if layers["drawing"].get("info",{}).get("status") == 1:
        from .drawing_obstacles import same_geometry
        if not same_geometry(layers["drawing"]["info"]["binding"],
                dict(width=raster.image.shape[1], height=raster.image.shape[0], frame_id="map",
                     origin_x=raster.origin_x, origin_y=raster.origin_y, heading_deg=0,
                     resolution=raster.resolution)):
            raise ValueError("CAD binding does not match installed map")


def recover(store, map_root, only=None, operation=None):
    # Never serve a mix of the old and new layers. A failure leaves the intent
    # in place and aborts boot before the registry, SL-Link or navigation load.
    root = Path(map_root).resolve()
    state = store.root.parent
    paths = [store._directory(only)/"restore.json"] if only else store.root.glob("*/restore.json")
    for path in paths:
        if only and not path.exists():
            continue
        intent = json.loads(path.read_bytes())
        mid = intent["mapId"]
        if only and (mid != only or operation != intent["operation"]):
            raise ValueError("another restore pending")
        if path.parent != store._directory(mid):
            continue
        if not store.enabled or any(intent[k] != v for k,v in store._identity(mid).items()):
            raise ValueError("restore requires correct publication settings")
        safe = re.sub(r"[^0-9A-Za-z._-]", "_",mid).strip("._")[:96]
        if not safe or mid in ("LIVE_MAP","live"):
            raise ValueError("unsafe map id")
        registry_path = state/"map_registry.json"
        registry = json.loads(registry_path.read_bytes())
        records = registry["map_registry"]
        for key,record in records.items():
            if key != mid and Path(record.get("bundle_dir","")).resolve() == root/safe:
                raise ValueError("map directory collision")
        bundle = root/safe
        if bundle.is_symlink() or (state/"map_states"/safe).is_symlink():
            raise ValueError("unsafe restore destination")
        if mid.startswith("draft_"):
            drafts = json.loads((root/".map-edit-drafts.json").read_bytes())
            if drafts["items"].get(mid,{}).get("state") != "published":
                raise ValueError("unpublished draft")
        old = store._index(mid)["head"]
        operation = intent["operation"]
        previous = store.lookup(mid, operation)
        if previous:
            if old["publicationId"] != previous["publicationId"]:
                raise ValueError("restore superseded")
            h, assets, layers = store.resolve(mid, old["publicationId"])
        else:
            if old["publishSeq"] != intent["expected"]:
                raise ValueError("stale restore")
            if "installing" not in intent and bundle.exists() and (
                    old.get("deleted") or compute_map_asset_revision(bundle) != old["assetRevision"]):
                raise ValueError("untracked changes in map bundle")
            try:
                if "expansion" in intent:
                    if old["publicationId"] != intent["target"]:
                        raise ValueError("stale expansion parent")
                    h, assets, layers = prepare_expansion(store, intent)
                else:
                    h, assets, layers = store.resolve(mid, intent["target"])
                    if h["deleted"]:
                        raise ValueError("deleted restore target")
                check_installation(assets, layers)
            except (ValueError, KeyError, OSError, RuntimeError) as error:
                if "installing" in intent or not bundle.exists():
                    raise
                # No working files changed. Keep the valid parent in service.
                store.resolve(mid, old["publicationId"])
                _atomic_json(path.parent/"rejected.json", dict(intent, reason=str(error)))
                path.unlink()
                _sync(path.parent)
                continue
            pin = _digest([old["publicationId"], h["assetRevision"], layers, operation])
            if intent.get("installing",pin) != pin:
                raise ValueError("install source changed")
            intent.update(installing=pin, install_time=intent.get("install_time",int(time.time())))
            _atomic_json(path, intent)
            h = dict(h, publishSeq=intent["expected"]+1, createdAt=intent["install_time"])
        directory = state/"map_states"/safe
        bundle.mkdir(parents=True,exist_ok=True)
        _sync(root)
        for name in ASSET_FILES:
            _replace_file(bundle/name,assets/name)
        _atomic_json(bundle/"map_info.json",dict(schemaVersion=3,mapId=mid,mapName=h["name"],
            assetRevision=h["assetRevision"],savedAt=h["createdAt"],files=dict(localization="loc_map.pcd",
            planning="plan_map.pcd",yaml="map.yaml",image="map.pgm")))
        raw = directory/"raw_grid"
        for name in ("map.yaml","map.pgm"):
            _replace_file(raw/name,assets/name)
        if layers["overlay"]:
            _replace_file(directory/"overlay.npy",base64.b64decode(layers["overlay"],validate=True))
        else:
            (directory/"overlay.npy").unlink(missing_ok=True)
        _atomic_json(directory/"map_overlay_state.json",dict(map_version=h["publishSeq"],
            last_edit_message="restored",regions=layers["regions"]))
        drawing = state/"drawing_layers"
        drawing.mkdir(exist_ok=True)
        drawing_path = drawing/(hashlib.sha256(mid.encode()).hexdigest()+".json")
        if layers["drawing"]:
            _atomic_json(drawing_path,layers["drawing"])
        else:
            drawing_path.unlink(missing_ok=True)
            _sync(drawing)
        records[mid] = dict(layers["alignment"],map_id=mid,name=h["name"],map_revision=h["assetRevision"],
            path=str(bundle),
            bundle_dir=str(bundle),loc_pcd_path=str(bundle/"loc_map.pcd"),plan_pcd_path=str(bundle/"plan_map.pcd"),
            yaml_path=str(bundle/"map.yaml"),image_path=str(bundle/"map.pgm"),saved_at=h["createdAt"],
            raw_grid_yaml_path=str(raw/"map.yaml"),raw_grid_image_path=str(raw/"map.pgm"),
            size_bytes=sum((bundle/f).stat().st_size for f in ASSET_FILES))
        _atomic_json(registry_path,registry)
        runtime = state/"scheduler_state.json"
        if runtime.exists():
            saved = json.loads(runtime.read_bytes())
            if (saved.get("task_config") or {}).get("map_id")==mid or saved.get("active_map_id")==mid:
                for key in ("task_config","current_path","active_map_id"):
                    saved.pop(key,None)
                saved.update(state="IDLE",replan_requested=False)
                _atomic_json(runtime,saved)
        _sync(state)
        # Until all runtime files have been installed and re-read, the published
        # index and its cloud outbox still reference the last complete version.
        if compute_map_asset_revision(bundle) != h["assetRevision"]:
            raise ValueError("installation checksum mismatch")
        check_installation(bundle, layers)
        for filename in ("map.yaml","map.pgm"):
            if (raw/filename).read_bytes() != (bundle/filename).read_bytes():
                raise ValueError("raw map installation mismatch")
        if not previous:
            # Keep the rollback reference until navigation has actually loaded
            # the installed grid and localization has confirmed its identity.
            _atomic_json(path.parent/"installed.json", dict(
                asset=h["assetRevision"], previous=old["publicationId"],
                operation=operation, verified=False, map=mid, trial="expansion" in intent,
                rollback=operation.startswith("auto-rollback-")))
            store.commit(mid, assets, operation_id=operation, expected_seq=intent["expected"],
                         asset_revision=h["assetRevision"], name=h["name"], layers=layers,
                         planning_revision=h["planningRevision"], template_revision=h["templateRevision"],
                         drawing_layer_version=h["drawingLayerVersion"], created_at=h["createdAt"], trial="expansion" in intent,
                         restored_from="" if "expansion" in intent else intent["target"])
        (path.parent/"unpublished.json").unlink(missing_ok=True)
        path.unlink()
        _sync(path.parent)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("state","device","map"):
        parser.add_argument("--"+key,required=True)
    parser.add_argument("--project",default="")
    parser.add_argument("--restore")
    parser.add_argument("--expected-seq",type=int)
    parser.add_argument("--operation")
    args = parser.parse_args()
    store = MapPublicationStore(args.state,args.project,args.device,enabled=True)
    if args.restore:
        if not args.expected_seq or not args.operation:
            parser.error("restore requires --expected-seq and --operation")
        schedule(store,args.map,args.restore,args.expected_seq,args.operation)
    else:
        for head in store.history(args.map):
            print(json.dumps(head,ensure_ascii=False))


if __name__ == "__main__":
    main()
