"""Canonical four-file cloud payload shared by sync and transport."""
import hashlib
import json
import os
import re


def _map_filename_prefix(map_name, map_id):
    # Keep Chinese names, but exclude path separators, header controls and
    # characters that prevent downloading these files on Windows.
    prefix = re.sub(r'[<>:"/\\|?*\x00-\x1f\x7f]', "_", str(map_name or "").strip())
    prefix = prefix[:80].strip(" .")
    if not prefix:
        prefix = re.sub(r"[^0-9A-Za-z._-]", "_", str(map_id or ""))[:80].strip(" .")
    return prefix or "map"

def prepare_export(job):
    publication = job.get("publication")
    local_dir = job["local_map_dir"]
    prefix = _map_filename_prefix(job.get("map_name"), job["map_id"])
    # This is the cloud export contract, independent of the full local
    # bundle required by Super-LIO. Never upload plan_map.pcd or extras.
    names = {
        name: "{}_{}".format(prefix, name)
        for name in ("loc_map.pcd", "map.pgm", "map.yaml", "map_info.json")
    }
    for name in names:
        if name == "map_info.json" and job.get("export_json"):
            continue
        if not os.path.isfile(os.path.join(local_dir, name)):
            raise RuntimeError("cloud map file missing: {}".format(name))

    with open(os.path.join(local_dir, "map.yaml"), encoding="utf-8") as handle:
        yaml_text = handle.read()
    yaml_text, replacements = re.subn(
        r"(?m)^image\s*:[^\r\n]*",
        lambda _match: "image: " + json.dumps(names["map.pgm"], ensure_ascii=False),
        yaml_text,
    )
    if replacements != 1:
        raise RuntimeError("cloud map YAML must contain exactly one image field")
    if job.get("export_json"):
        manifest = json.loads(job["export_json"])
    else:
        with open(os.path.join(local_dir, "map_info.json"), encoding="utf-8") as handle:
            manifest = json.load(handle)
    manifest["files"] = {
        "localization": names["loc_map.pcd"],
        "yaml": names["map.yaml"],
        "image": names["map.pgm"],
    }
    # The registry paths describe the local bundle; export relative cloud
    # filenames for the corresponding assets instead.
    if isinstance(manifest.get("map"), dict):
        manifest["map"].pop("plan_pcd_path", None)
        for field, name in (("loc_pcd_path", "loc_map.pcd"),
                            ("yaml_path", "map.yaml"), ("image_path", "map.pgm")):
            if field in manifest["map"]:
                manifest["map"][field] = names[name]
    cloud_data = {
        "map.yaml": yaml_text.encode("utf-8"),
        "map_info.json": json.dumps(manifest, ensure_ascii=False, indent=2).encode("utf-8"),
    }
    if publication:
        # Hash the actual export, including the rewritten YAML, not the local bundle.
        manifest["sha256"] = {}
        for source in ("loc_map.pcd","map.pgm","map.yaml"):
            digest = hashlib.sha256()
            if source in cloud_data:
                digest.update(cloud_data[source])
            else:
                with open(os.path.join(local_dir,source),"rb") as stream:
                    for block in iter(lambda: stream.read(65536), b""):
                        digest.update(block)
            manifest["sha256"][names[source]] = digest.hexdigest()
        cloud_data["map_info.json"] = json.dumps(manifest,ensure_ascii=False,sort_keys=True).encode()
    return names, cloud_data, manifest
