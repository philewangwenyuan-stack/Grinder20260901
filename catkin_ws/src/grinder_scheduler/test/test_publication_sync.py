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
    # A valid target at scheduling time may have been rejected before reboot.
    map_restore.schedule(store,"B",first["publicationId"],2,"obsolete")
    folder = store._directory("B")
    rejection = folder/(first["publicationId"]+".rejected.json")
    rejection.write_text("{}")
    map_restore.recover(store,root)
    assert (root/"B/map.pgm").read_bytes()==b"larger"
    assert store._index("B")["head"]["publishSeq"]==2
    assert not (folder/"restore.json").exists()
    rejection.unlink()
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


@pytest.mark.parametrize("degrade", [False, True])
def test_trial_acceptance_releases_transfer(node, tmp_path, monkeypatch, degrade):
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
    marker = dict(map="B", operation="trial", base="parent", trial=True, asset=head["assetRevision"], accepted=False)
    _atomic_json(path, marker)
    node._motion=SimpleNamespace(latched=False)
    node._disc_evidence=node._expansion_wheels=SimpleNamespace(stopped=lambda now:True)
    node._chassis_connection_for_report=lambda:True
    node.last_chassis_status=SimpleNamespace(disc_enabled=False,disc_speed_feedback=0)
    node._map_trial = trial = Trial("B", path, marker)
    node._localization_status_lock = threading.Lock()
    node._localization_status_at = trial.started
    node._localization_status = dict(ready=True, state="READY", quality_valid=True,
                                     map_id="B",map_revision=head["assetRevision"])
    node._localization_motion_status = lambda: (True,"",node._localization_status)
    node._localization_status.update(observation_ns=int(trial.started*1e9)-1, good_frames=20,
                                     base_only=True, base_evidence=True, parent_verified=True, parent_revision="parent",
                                     parent_operation="trial", parent_observation_ns=int(trial.started*1e9)-1)
    trial.started -= 3
    trial.since, trial.last, trial.samples = trial.started, node._localization_status_at-.2, 12
    if degrade:
        from grinder_scheduler import map_trial
        check = map_trial.verify_working_copy
        def change_quality(*args, **kwargs):
            result = check(*args, **kwargs)
            node._localization_status["quality_valid"] = False
            return result
        monkeypatch.setattr(map_trial, "verify_working_copy", change_quality)
        trial.tick(node)
        assert not accepted_trial(store, "B", head)
        assert node._map_trial is trial and trial.samples == 0
        return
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
    assert len(response.items[0].thumbnail_image_b64) == 70000
    assert not pages[0].items[0].thumbnail_image_b64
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
    req.history_before=999
    assert call().result==pb.RESULT_FAILED
    req.retry_map_id="B"
    assert call().result==pb.RESULT_FAILED
    req.retry_map_id=""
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
    node._disc_evidence=node._expansion_wheels=SimpleNamespace(stopped=lambda _:True)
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


def test_trial_guard_before_mutation_and_cloud_rollback(node,tmp_path):
    from grinder_scheduler.map_publications import _atomic_json, snapshot_layers
    from grinder_scheduler.map_trial import resume_interrupted
    store=node._map_publications
    v1=publish_saved(node,"B","save")
    client=transport()
    accepted=[]
    def commit(manifest):
        assert manifest["parentId"]==(accepted[-1]["publicationId"] if accepted else "")
        accepted.append(manifest)
        return dict(manifest,committed=True)
    authority=SimpleNamespace(query=lambda _:None,commit=commit)
    store.pump(client,authority)
    record=node._find_recorded_map_by_id("B")
    (tmp_path/"source/map.pgm").write_bytes(b"expanded")
    record["map_revision"]=compute_map_asset_revision(tmp_path/"source")
    v2=store.commit("B",record["bundle_dir"],operation_id="trial",expected_seq=1,
        asset_revision=record["map_revision"],name=record["name"],planning_revision="p",
        template_revision="t",drawing_layer_version=0,layers=snapshot_layers(node,"B",record),trial=True)
    folder=store._directory("B")
    marker=dict(map="B",operation="trial",trial=True,asset=record["map_revision"],
                accepted=False,previous=v1["publicationId"])
    _atomic_json(folder/"installed.json",marker)
    node._map_trial=None
    resume_interrupted(node)
    assert node._map_trial is None
    with pytest.raises(ValueError):
        store.restore("B",v2["publicationId"],"delete",2,delete=True)
    assert store._index("B")["head"]["publishSeq"]==2
    _atomic_json(folder/(v2["publicationId"]+".rejected.json"),marker)
    old,assets,layers=store.resolve("B",v1["publicationId"])
    _atomic_json(folder/"installed.json",dict(trial=False))
    store.commit("B",assets,operation_id="rollback",expected_seq=2,asset_revision=old["assetRevision"],
        name=old["name"],planning_revision=old["planningRevision"],template_revision=old["templateRevision"],
        drawing_layer_version=0,layers=layers,restored_from=v1["publicationId"])
    store.pump(client,authority)
    store.pump(client,authority)
    assert [row["publishSeq"] for row in accepted]==[1,3]
    assert accepted[-1]["localParentId"]==store._index("B")["head"]["parentId"]==v2["publicationId"]
    assert accepted[-1]["restoredFrom"]==v1["publicationId"]
    assert store._receipt("B")["ackSeq"]==3


def test_conflict_reconciliation_only_accepts_exact_receipt(node):
    store=node._map_publications
    v=publish_saved(node,"B","save")
    client=transport()
    authority=SimpleNamespace(query=lambda _:{"conflict":True},commit=Mock())
    store.pump(client,authority)
    assert store._receipt("B")["state"]=="conflict"
    store.retry("B",v["publicationId"])
    authority.query=lambda _:None
    store.pump(client,authority)
    assert store._receipt("B")["state"]=="conflict"
    store.retry("B",v["publicationId"])
    authority.query=lambda e:dict(e,committed=True)
    store.pump(client,authority)
    assert store._receipt("B")["ackId"]==v["publicationId"]
    client._upload_map.assert_not_called()
    authority.commit.assert_not_called()


def test_platform_lost_commit_recovered_by_query(node, monkeypatch):
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from grinder_scheduler.platform_integration import PlatformFileSync
    monkeypatch.setenv("no_proxy", "127.0.0.1")
    calls = []
    receipts = {}

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            manifest = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            calls.append((self.path, self.headers.get("token"), manifest))
            key = manifest["exportManifestId"]
            if self.path == "/commit":
                receipts[key] = dict(manifest, committed=True)
                self.send_error(503)
                return
            body = json.dumps(dict(success=True, data=receipts.get(key, {"found": False}))).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    store = node._map_publications
    head = publish_saved(node, "B", "save")
    tx = transport()
    with HTTPServer(("127.0.0.1", 0), Handler) as server:
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            client = PlatformFileSync("http://127.0.0.1:%s" % server.server_port, "", "", "project", "",
                                      publication_query_path="/query", publication_commit_path="/commit")
            client._platform_token = "offline"
            store.pump(tx, client.authority)
            assert store.status("B", head)["state"] == "retry"
            store.retry("B", head["publicationId"])
            store.pump(tx, client.authority)
            assert store.status("B", head)["state"] == "confirmed"
            assert [entry[0] for entry in calls] == ["/query", "/commit", "/query"]
            assert all(token == "offline" and body == calls[0][2] for _, token, body in calls)
            tx._upload_map.assert_called_once()
        finally:
            server.shutdown()
            worker.join()


def test_invalid_configuration_and_mismatched_receipt(node):
    from grinder_scheduler.platform_integration import PlatformFileSync
    store = node._map_publications
    head = publish_saved(node, "B", "save")
    client = PlatformFileSync("http://127.0.0.1", "user", "offline", "project", "",
                              enabled=True, publication_query_path="/query")
    client.publications = store
    tx = transport()
    client._worker = Mock()
    client.start()
    client.stop()
    store.pump(tx, client.authority)
    assert store.status("B", head)["state"] == "configuration_error"
    tx._upload_map.assert_not_called()
    store.sync_configuration_error = False
    path = store._directory("B")/"transfer.json"
    path.write_text(json.dumps(dict(state="confirmed", id=head["publicationId"],
                                    ackId="wrong", ackSeq=1, authorityDone=1)))
    assert store.status("B", head)["state"] == "conflict"
    store.retry("B", head["publicationId"])
    authority = Mock()
    authority.query.return_value = None
    store.pump(tx, authority)
    authority.query.assert_called_once()
    tx._upload_map.assert_not_called()
    assert store.status("B", head)["state"] == "conflict"


def test_raw_grid_version_and_legacy_equivalence(node, tmp_path):
    from grinder_scheduler.map_publications import verify_working_copy
    raw = tmp_path/"raw_grid"
    raw.mkdir()
    record = node._find_recorded_map_by_id("B")
    for folder, pixel in ((tmp_path/"source", 254), (raw, 255)):
        (folder/"map.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0,0,0]\n")
        (folder/"map.pgm").write_bytes(b"P5\n2 2\n255\n"+bytes([pixel])*4)
    rev = record["map_revision"] = compute_map_asset_revision(tmp_path/"source")
    assert verify_working_copy(node, "B", rev) is None
    publish_saved(node, "B", "v1")
    assert verify_working_copy(node, "B", rev)["rawGridRevision"]
    (raw/"map.pgm").write_bytes(b"P5\n2 2\n255\n"+bytes(4))
    with pytest.raises(ValueError):
        verify_working_copy(node, "B", rev)
    with pytest.raises(ValueError):
        publish_saved(node, "B", "bad")
    assert node._map_publications._index("B")["head"]["publishSeq"] == 1


def test_foreign_transaction_blocks_legacy_fallback(node,tmp_path):
    from grinder_scheduler.map_publications import verify_working_copy
    from grinder_scheduler.map_restore import recover
    store=node._map_publications
    old=MapPublicationStore(tmp_path, "old", "device", True)
    folder=old._directory("B")
    folder.mkdir(parents=True)
    intent=folder/"restore.json"
    intent.write_text(json.dumps(dict(old._identity("B"),operation="install",installing="partial")))
    with pytest.raises(RuntimeError, match="身份"):
        recover(store,tmp_path)
    assert intent.exists()
    with pytest.raises(ValueError):
        verify_working_copy(node,"B",node._find_recorded_map_by_id("B")["map_revision"])


@pytest.mark.parametrize("marker", ["installed.json","unpublished.json","restore.json"])
def test_foreign_device_not_allowed_to_recover(tmp_path,marker):
    source=MapPublicationStore(tmp_path,"project","first",True)
    target=MapPublicationStore(tmp_path,"project","second",True)
    folder=source._directory("B")
    folder.mkdir(parents=True)
    path=folder/marker
    path.write_text(json.dumps(dict(source._identity("B"),map="B",trial=True,armed=True)))
    with pytest.raises(RuntimeError,match="身份"):
        target.check_recovery_identity()
    source.check_recovery_identity()
    assert path.exists()


def test_ram_grid_and_genuine_legacy_raster(node,tmp_path):
    from grinder_scheduler.map_publications import verify_working_copy
    from grinder_scheduler.map_service import MapService
    from grinder_scheduler.map_grid_utils import saved_image_to_grid
    import numpy as np
    record=node._find_recorded_map_by_id("B")
    folder=tmp_path/"source"
    (folder/"map.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [-1,2,0]\n")
    (folder/"map.pgm").write_bytes(b"P5\n2 2\n255\n"+bytes([0,205,254,254]))
    rev=record["map_revision"]=compute_map_asset_revision(folder)
    record.update(raw_grid_yaml_path=str(folder/"map.yaml"),raw_grid_image_path=str(folder/"map.pgm"))
    service=MapService()
    source=SimpleNamespace(frame_id="map",width=2,height=2,resolution=.05,origin_x=-1.,origin_y=2.,stamp_ms=1)
    assert service.set_raw_grid(source, saved_image_to_grid(np.array([[0,205],[254,254]],np.uint8)))
    assert verify_working_copy(node,"B",rev,service=service) is None
    assert service.set_raw_grid(source, np.zeros((2,2),np.int8))
    with pytest.raises(ValueError):
        verify_working_copy(node,"B",rev,service=service)


def test_ack_requires_exact_remote_files(node):
    store = node._map_publications
    publish_saved(node, "B", "save")
    def wrong_files(export):
        assert len(export["fileSha256"]) == 4
        assert not any(k.endswith("plan_map.pcd") for k in export["fileSha256"])
        export["fileSha256"][next(iter(export["fileSha256"]))] = "0"*64
        return dict(export, committed=True)
    store.pump(transport(), SimpleNamespace(query=lambda _:None, commit=wrong_files))
    assert store._receipt("B")["state"] == "conflict"


def test_rotation_metadata_is_display_only():
    from grinder_scheduler.map_publications import expansion_block
    assert not expansion_block(dict(app_rotation_deg=90, rotation_alignment_delta_deg=-35))
    assert expansion_block(dict(grid_yaw=1))
    assert expansion_block(dict(app_rotation_deg=float("nan")))


def test_replacement_invalidates_previous_installation(node, tmp_path):
    from grinder_scheduler.map_publications import _atomic_json
    store = node._map_publications
    first = publish_saved(node, "B", "first")
    path = store._directory("B")/"installed.json"
    record = node._find_recorded_map_by_id("B")
    marker = dict(map="B", operation="first", asset=record["map_revision"], trial=False, verified=True)
    _atomic_json(path, marker)
    (tmp_path/"source/map.pgm").write_bytes(b"replacement")
    record["map_revision"] = compute_map_asset_revision(tmp_path/"source")
    second = publish_saved(node, "B", "second")
    repaired = json.loads(path.read_bytes())
    assert repaired["publicationId"] == second["publicationId"] and not repaired["verified"]
    _atomic_json(path, marker)
    assert store.installation("B", store._index("B")["head"], persist=True) == repaired
    _atomic_json(path, dict(repaired, publicationId=first["publicationId"]))
    with pytest.raises(ValueError):
        store.require_writable("B")
