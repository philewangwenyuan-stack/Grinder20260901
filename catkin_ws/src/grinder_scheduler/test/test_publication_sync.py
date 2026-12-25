"""S5 isolated map generations, outbox recovery and conditional remote confirmation."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from grinder_scheduler.map_publications import MapPublicationStore, publish_saved
from grinder_scheduler.map_asset_revision import ASSET_FILES, compute_map_asset_revision


@pytest.fixture
def node(tmp_path):
    bundle = tmp_path/"source"
    bundle.mkdir()
    for file in ASSET_FILES:
        (bundle/file).write_bytes(file.encode())
    (bundle/"map.yaml").write_text("image: map.pgm\n")
    store = MapPublicationStore(tmp_path,"project","device",True)
    store.sync_enabled = True
    record = dict(bundle_dir=str(bundle),name="garage",map_revision=compute_map_asset_revision(bundle))
    return SimpleNamespace(_map_publications=store,_find_recorded_map_by_id=lambda mid:record,
        _map_state_dir=lambda mid:tmp_path,_is_live_map_id=lambda mid:False,
        _is_editing_draft=lambda mid:False,_drawings=lambda:SimpleNamespace(inspect_layer=lambda mid:{}))


def transport():
    return SimpleNamespace(get_project_id=lambda:"project",_upload_map=Mock())


def test_boundaries_and_rollback(node,tmp_path):
    store=node._map_publications
    first=publish_saved(node,"B","save")
    assert publish_saved(node,"B","save")==first
    assert publish_saved(node,"B","noop")["publishSeq"]==1
    record=node._find_recorded_map_by_id("B")
    (tmp_path/"source/map.pgm").write_bytes(b"larger")
    record["map_revision"]=compute_map_asset_revision(tmp_path/"source")
    second=publish_saved(node,"B","extend")
    old=store.resolve("B",first["publicationId"])
    assert (old[1]/"map.pgm").read_bytes()==b"map.pgm"
    assert store.resolve("B",second["publicationId"])[1]!=old[1]
    rollback=store.restore("B",first["publicationId"],"rollback",2)
    assert rollback["publishSeq"]==3 and rollback["publicationId"]!=first["publicationId"]
    assert store.resolve("B",rollback["publicationId"])[1]==old[1]
    assert store.restore("B",rollback["publicationId"],"delete",3,delete=True)["publishSeq"]==4
    assert [h["publishSeq"] for h in store.history("B")]==[4,3,2,1]
    with pytest.raises(ValueError):
        store.restore("B",first["publicationId"],"stale",1)


def test_templates_and_rename(node,tmp_path):
    store=node._map_publications
    publish_saved(node,"B")
    (tmp_path/"map_overlay_state.json").write_text(json.dumps({"regions":{"work_regions":[{"name":"A"}]}}))
    publish_saved(node,"B")
    node._find_recorded_map_by_id("B")["name"]="new"
    publish_saved(node,"B")
    latest,template,first=store.history("B")
    assert template["templateRevision"]!=first["templateRevision"]
    assert latest["planningRevision"]==first["planningRevision"]
    assert latest["assetRevision"]==first["assetRevision"]
    assert latest["name"]=="new"


def test_retry_after_restart_and_unconfirmed_display(node,tmp_path):
    store=node._map_publications
    publish_saved(node,"B")
    remote=transport()
    remote._upload_map.side_effect=IOError("lost")
    store.pump(remote)
    restarted=MapPublicationStore(tmp_path,"project","device",True)
    restarted.sync_enabled=True
    head=next(restarted.history("B"))
    assert restarted.status("B",head)["state"]=="retry"
    restarted.retry("B",head["publicationId"])
    remote._upload_map.side_effect=None
    restarted.pump(remote)
    restarted.pump(remote)
    assert remote._upload_map.call_count==2
    result=restarted.status("B",head)
    assert result["state"]=="uploaded" and not result.get("ackSeq")


def test_lost_ack_and_conflict(node):
    store=node._map_publications
    publish_saved(node,"B")
    remote=transport()
    api=Mock()
    api.query.return_value=None
    api.commit.side_effect=TimeoutError
    store.pump(remote,api)
    head=next(store.history("B"))
    store.retry("B",head["publicationId"])
    api.query.return_value=dict(api.commit.call_args[0][0],committed=True)
    store.pump(remote,api)
    assert store.status("B",head)["ackSeq"]==1
    assert api.commit.call_count==remote._upload_map.call_count==1
    node._find_recorded_map_by_id("B")["name"]="new"
    publish_saved(node,"B")
    store.pump(remote,api)
    result=store.status("B",next(store.history("B")))
    assert result["state"]=="conflict" and result["ackSeq"]==1


def test_project_isolation_and_draft(node,tmp_path):
    store=node._map_publications
    node._is_editing_draft=lambda mid:True
    publish_saved(node,"B")
    assert not store.root.exists()
    node._is_editing_draft=lambda mid:False
    publish_saved(node,"B")
    remote=transport()
    remote.get_project_id=lambda:"other"
    store.pump(remote)
    assert store._receipt("B")["stage"]=="project"
    remote._upload_map.assert_not_called()
    assert not list(MapPublicationStore(tmp_path,"other","device",True).history("B"))


def test_interrupted_restore_replays_before_boot(node,tmp_path,monkeypatch):
    from grinder_scheduler import map_restore
    store=node._map_publications
    record=node._find_recorded_map_by_id("B")
    for key in ("loc_map.pcd","plan_map.pcd"):
        (tmp_path/"source"/key).write_bytes(b"POINTS 1\nDATA ascii\n0 0 0\n")
    (tmp_path/"source/map.yaml").write_text("image: map.pgm\norigin: [-2, -3, 0]\nresolution: 0.05\n")
    image=b"P5\n1 1\n255\n\xfe"
    (tmp_path/"source/map.pgm").write_bytes(image)
    record["map_revision"]=compute_map_asset_revision(tmp_path/"source")
    first=publish_saved(node,"B")
    (tmp_path/"map_registry.json").write_text(json.dumps(dict(map_registry={"B":record})))
    record["name"]="renamed"
    (tmp_path/"source/map.pgm").write_bytes(b"larger")
    record["map_revision"]=compute_map_asset_revision(tmp_path/"source")
    publish_saved(node,"B")
    root=tmp_path/"maps"
    root.mkdir()
    (tmp_path/"source").rename(root/"B")
    map_restore.schedule(store,"B",first["publicationId"],2,"roll")
    write=map_restore._replace_file
    def fail(path,src):
        if path.name=="map.pgm":
            raise OSError("interrupted")
        write(path,src)
    monkeypatch.setattr(map_restore,"_replace_file",fail)
    with pytest.raises(OSError):
        map_restore.recover(store,root)
    assert store._index("B")["head"]["publishSeq"]==2
    monkeypatch.setattr(map_restore,"_replace_file",write)
    map_restore.recover(store,root)
    map_restore.recover(store,root)
    assert next(store.history("B"))["publishSeq"]==3
    assert (root/"B/map.pgm").read_bytes()==image
    restored=json.loads((tmp_path/"map_registry.json").read_bytes())["map_registry"]["B"]
    assert restored["name"]=="garage"
    assert restored["map_revision"]==compute_map_asset_revision(root/"B")
    from grinder_scheduler.map_publications import confirm_installation
    proof = store._directory("B")/"installed.json"
    node._localization_motion_status=lambda:(True, "", dict(map_id="B", map_revision="old"))
    with pytest.raises(ValueError):
        confirm_installation(node,"B",restored["map_revision"])
    assert not json.loads(proof.read_bytes())["verified"]
    node._localization_motion_status=lambda:(True, "", dict(map_id="B", map_revision=restored["map_revision"]))
    confirm_installation(node,"B",restored["map_revision"])
    assert json.loads(proof.read_bytes())["verified"]


def test_catalog_unconfirmed_then_matching_receipt(node):
    from sl_link.message_gen import sl_link_pb2 as pb
    store=node._map_publications
    first=publish_saved(node,"B")
    remote=transport()
    store.pump(remote)
    response=pb.MapCatalogResponse()
    item=response.items.add(map_id="B",name="garage",map_revision=node._find_recorded_map_by_id("B")["map_revision"])
    store.describe(response,node._find_recorded_map_by_id)
    assert item.publication_id==first["publicationId"] and item.sync_state=="uploaded"
    assert not item.cloud_ack_seq
    store.strip(response)
    assert not item.publication_id and not item.sync_state


def test_snapshot_integrity_failure_blocks_upload(node):
    store=node._map_publications
    first=publish_saved(node,"B")
    remote=transport()
    path=store.resolve("B",first["publicationId"])[1]/"map.yaml"
    path.write_bytes(b"damaged")
    store.pump(remote)
    assert store._receipt("B")["stage"]=="verify"
    remote._upload_map.assert_not_called()


def test_save_replay_checks_identity_before_mutating_registry(node):
    from sl_link.message_gen import sl_link_pb2 as pb
    from grinder_scheduler.map_edit_drafts import MapEditDraftMixin
    node.sl_link_server=SimpleNamespace(pb=pb)
    reply=pb.MapSaveResponse(result=pb.RESULT_SUCCESS,map_id="B",request_id="save").SerializeToString()
    node._save_with_draft=Mock(return_value=(reply,pb.MSG_ID_MAP_SAVE_RESPONSE,pb.COMP_SCHEDULER))
    request=pb.MapSaveRequest(map_id="B",map_name="garage",request_id="save")
    send=lambda:MapEditDraftMixin.handle_map_save_request(node,request.SerializeToString())[0]
    assert send()==send()==reply
    request.map_name="other"
    assert pb.MapSaveResponse.FromString(send()).result==pb.RESULT_FAILED
    assert node._save_with_draft.call_count==1


def test_offline_versions_drain_in_order_and_delete_never_uploads_files(node):
    store=node._map_publications
    first=publish_saved(node,"B")
    node._find_recorded_map_by_id("B")["name"]="other"
    second=publish_saved(node,"B")
    store.restore("B",second["publicationId"],"delete",2,delete=True)
    remote=transport()
    for _ in range(4):
        store.pump(remote)
    sent=[call[0][0]["publication"]["publicationId"] for call in remote._upload_map.call_args_list]
    assert sent==[first["publicationId"],second["publicationId"]]
    assert store._receipt("B")["state"]=="local_delete"


def test_failed_publication_blocks_use_until_retry(node, tmp_path, monkeypatch):
    from grinder_scheduler.map_publications import verify_working_copy
    publish_saved(node, "B", "save")
    store = node._map_publications
    first = store._index("B")["head"]
    commit = store.commit
    (tmp_path/"map_overlay_state.json").write_text(json.dumps(dict(regions={"work_regions": [1]})))
    with pytest.raises(ValueError):
        verify_working_copy(node, "B", first["assetRevision"])
    monkeypatch.setattr(store, "commit", Mock(side_effect=OSError("full")))
    with pytest.raises(OSError):
        publish_saved(node, "B", "update")
    assert store._index("B")["head"] == first
    with pytest.raises(ValueError):
        verify_working_copy(node, "B", first["assetRevision"])
    monkeypatch.setattr(store, "commit", commit)
    updated = publish_saved(node, "B", "update")
    assert updated["publishSeq"] == 2
    assert verify_working_copy(node, "B", first["assetRevision"])["publicationId"] == updated["publicationId"]


def test_trial_holds_transfer_and_rejection_skips_failed_asset(node, tmp_path):
    from grinder_scheduler.map_publications import _atomic_json
    store = node._map_publications
    receipt = publish_saved(node, "B")
    folder = store._directory("B")
    head = store._index("B")["head"]
    marker = dict(trial=True, asset=head["assetRevision"], accepted=False)
    _atomic_json(folder/"installed.json", marker)
    client = transport()
    store.pump(client)
    client._upload_map.assert_not_called()
    _atomic_json(folder/(receipt["publicationId"]+".rejected.json"), marker)
    store.pump(client)
    assert store._receipt("B")["done"] == 1
    client._upload_map.assert_not_called()


def test_trial_acceptance_releases_transfer(node, tmp_path):
    from grinder_scheduler.map_publications import _atomic_json
    from grinder_scheduler.map_trial import Trial
    import threading
    store = node._map_publications
    from grinder_scheduler.map_publications import accepted_trial, snapshot_layers
    record = node._find_recorded_map_by_id("B")
    store.commit("B", record["bundle_dir"], operation_id="trial", expected_seq=0,
        asset_revision=record["map_revision"], name=record["name"], planning_revision="p",
        template_revision="t", drawing_layer_version=0, layers=snapshot_layers(node,"B",record), trial=True)
    head = store._index("B")["head"]
    assert not accepted_trial(store, "B", head)
    path = store._directory("B")/"installed.json"
    marker = dict(map="B", operation="trial", trial=True, asset=head["assetRevision"], accepted=False)
    _atomic_json(path, marker)
    node._map_trial = trial = Trial("B", path, marker)
    node._localization_status_lock = threading.Lock()
    node._localization_status_at = trial.started
    node._localization_status = dict(ready=True, state="READY", quality_valid=True,
                                     map_id="B",map_revision=head["assetRevision"])
    node._localization_motion_status = lambda: (True,"",node._localization_status)
    trial.started -= 3
    trial.since, trial.last, trial.samples = trial.started, node._localization_status_at-.2, 12
    trial.tick(node)
    assert node._map_trial is None and json.loads(path.read_bytes())["accepted"]
    assert accepted_trial(store, "B", head)
    client = transport()
    store.pump(client)
    client._upload_map.assert_called_once()


def test_authority_reconciles_previous_upload_and_rejects_wrong_identity(node):
    store = node._map_publications
    publish_saved(node, "B", "save")
    cloud = transport()
    store.pump(cloud)
    assert store._receipt("B")["state"] == "uploaded"
    authority = SimpleNamespace(query=lambda export:dict(export, committed=True), commit=Mock())
    store.pump(cloud, authority)
    assert store._receipt("B")["ackSeq"] == 1
    assert cloud._upload_map.call_count == 1
    authority.commit.assert_not_called()


def test_directory_split_and_oversized_thumbnail():
    from grinder_scheduler.map_catalog_pages import split
    from sl_link.message_gen import sl_link_pb2 as pb
    response = pb.MapCatalogResponse(map_contract_version=1, device_id="D", project_id="P", total_count=410)
    for i in range(410):
        response.items.add(map_id=str(i), publication_id=str(i), publish_seq=i+1, map_revision="a"*64,
                           thumbnail_image_b64="b"*(70000 if i==0 else 500))
    pages = split(pb,response,"id")
    assert len(pages)>1
    for i,p in enumerate(pages):
        assert p.ByteSize()<=65000 and p.device_id=="D" and p.project_id=="P"
        assert p.request_id=="id" and p.page_index==i and p.page_count==len(pages)
    assert [v.publish_seq for p in pages for v in p.items]==list(range(1,411))


def test_history_restore_requires_current_head_and_stopped_latch(node):
    import threading
    import uuid
    from grinder_scheduler.map_catalog_pages import dispatch
    from sl_link.message_gen import sl_link_pb2 as pb
    store = node._map_publications
    versions = []
    for i in range(17):
        node._find_recorded_map_by_id("B")["name"] = "name"+str(i)
        versions.append(publish_saved(node,"B","save"+str(i)))
    req = pb.MapCatalogRequest(paged=True,map_contract_version=1, request_id=str(uuid.uuid4()), history_map_id="B",
        expected_device="device", expected_project="project", expected_head=versions[-1]["publicationId"])
    def call():
        return dispatch(node,req,pb,lambda:True)[0]
    first = call()
    assert first.history_before==3 and len(first.items)==15
    req.history_before=first.history_before
    assert [i.publish_seq for i in call().items]==[2,1]
    req.history_before=0
    req.restore_publication_id=versions[0]["publicationId"]
    intent=store._directory("B")/"restore.json"
    node._map_mode_delete_lock=threading.RLock()
    node._emergency_reset_lock=threading.Lock()
    node._hot_pending=node._map_switching=node._map_trial=False
    node.task_config=SimpleNamespace(task_id="old")
    node._motion=SimpleNamespace(latched=False)
    node.last_chassis_status=SimpleNamespace(disc_enabled=False,disc_speed_feedback=0)
    node._chassis_connection_for_report=lambda:True
    node._expansion_wheels=SimpleNamespace(stopped=lambda _:True)
    assert call().result==pb.RESULT_FAILED and not intent.exists()
    node._motion.latched=True
    req.expected_head="stale"
    assert call().result==pb.RESULT_FAILED and not intent.exists()
    req.expected_head=versions[-1]["publicationId"]
    node.last_chassis_status.disc_speed_feedback=10
    assert call().result==pb.RESULT_FAILED and not intent.exists()
    node.last_chassis_status.disc_speed_feedback=0
    connection=iter([True,True,False])
    assert dispatch(node,req,pb,lambda:next(connection))[0].result==pb.RESULT_FAILED
    assert not intent.exists()
    response=call()
    assert response.result==pb.RESULT_SUCCESS, response.message
    from grinder_scheduler.map_activation import busy
    assert busy(node)
    catalog=pb.MapCatalogResponse()
    catalog.items.add(map_id="B",name="name16",map_revision=node._find_recorded_map_by_id("B")["map_revision"])
    store.describe(catalog,node._find_recorded_map_by_id,node)
    assert catalog.items[0].sync_state=="restore_pending" and catalog.items[0].asset_state==3
    assert not node.task_config.task_id
    assert node._restore_pending and json.loads(intent.read_bytes())["expected"]==17
    assert store._index("B")["head"]["publishSeq"]==17


def test_layer_cache_invalidates_same_size_replacement(node,tmp_path):
    from grinder_scheduler.map_publications import working_layer_hash, snapshot_layers, _digest
    path = tmp_path/"overlay.npy"
    path.write_bytes(b"before")
    record = node._find_recorded_map_by_id("B")
    first = working_layer_hash(node,"B",record)
    assert first == _digest(snapshot_layers(node,"B",record))
    other = tmp_path/"replacement"
    other.write_bytes(b"after!")
    other.replace(path)
    assert first != working_layer_hash(node,"B",record)
    assert working_layer_hash(node,"B",record) == _digest(snapshot_layers(node,"B",record))
