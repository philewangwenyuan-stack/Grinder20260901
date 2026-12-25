"""Negotiated directory pages and explicit offline recovery intents."""
import time
import uuid

from .map_activation import busy, new_session
from .map_publications import verify_working_copy, accepted_trial
from .map_restore import schedule


def split(pb, response, request_id):
    header = pb.MapCatalogResponse()
    header.CopyFrom(response)
    header.ClearField("items")
    header.request_id = request_id
    pages = [pb.MapCatalogResponse.FromString(header.SerializeToString())]
    size = header.ByteSize()
    for item in response.items:
        if item.ByteSize() + header.ByteSize() > 63980:
            item.ClearField("thumbnail_image_b64")
        cost = item.ByteSize() + 8
        if cost + header.ByteSize() > 64000:
            raise ValueError("单张地图元数据过大")
        if size + cost > 64000:
            pages.append(pb.MapCatalogResponse.FromString(header.SerializeToString()))
            size = header.ByteSize()
        pages[-1].items.add().CopyFrom(item)
        size += cost
    if len(pages) > 512:
        raise ValueError("地图目录过大")
    for i, page in enumerate(pages):
        page.page_index, page.page_count = i, len(pages)
        if page.ByteSize() > 65000:
            raise ValueError("目录页超过限制")
    return pages


def restorable(store, mid, h):
    return (h.get("layerHash") and not h["deleted"] and
            not (store._directory(mid)/(h["publicationId"]+".rejected.json")).exists() and
            (not h.get("trialOperation") or accepted_trial(store, mid, h)))


def history(node, req, pb, connected):
    store, mid = node._map_publications, req.history_map_id
    if not store.enabled or (req.expected_device, req.expected_project) != (store.device, store.project):
        raise ValueError("设备或项目不一致，或未开放版本管理")
    head = store._index(mid)["head"]
    if not head or head["publicationId"] != req.expected_head or head["deleted"]:
        raise ValueError("版本已变化，请刷新目录")
    result = pb.MapCatalogResponse(result=pb.RESULT_SUCCESS, map_contract_version=1,
        history_map_id=mid, project_id=store.project, device_id=store.device)
    target = req.restore_publication_id
    if target:
        if target == req.expected_head or req.history_before:
            raise ValueError("请选择历史版本")
        if not connected or not connected() or not node._motion.latched:
            raise ValueError("请确认双通道已连接并锁存急停")
        h, _, _ = store.resolve(mid, target, verify_assets=False)
        if not restorable(store, mid, h) or not restorable(store, mid, head):
            raise ValueError("当前版本或目标版本未核验")
        with node._map_mode_delete_lock, node._emergency_reset_lock:
            if (busy(node) or node._map_trial or node._hot_pending or node._map_switching
                    or getattr(node, "_restore_pending", False)
                    or store._index(mid)["head"] != head):
                raise ValueError("设备忙或版本已变化，请刷新")
            verify_working_copy(node, mid, head["assetRevision"])
            def check_stop():
                status = node.last_chassis_status
                if (not connected() or busy(node) or not node._motion.latched
                        or not node._chassis_connection_for_report()
                        or not node._expansion_wheels.stopped(time.monotonic())
                        or status.disc_enabled or status.disc_speed_feedback != 0):
                    raise ValueError("请确认连接及急停锁存，等待双轮及磨盘停稳")

            check_stop()
            # Recheck after potentially expensive verification of the archived PCDs.
            schedule(store, mid, target, head["publishSeq"], req.request_id, before_write=check_stop)
            node._restore_pending = True
            new_session(node)
        result.message = "已登记恢复，需重启板端服务并重新定位"
        return result
    for h in store.history(mid):
        if req.history_before and h["publishSeq"] >= req.history_before:
            continue
        if len(result.items) == 15:
            result.history_before = result.items[-1].publish_seq
            break
        state = "current" if h == head else ("historical" if restorable(store,mid,h) else "unavailable")
        result.items.add(map_id=mid, name=h["name"], publish_seq=h["publishSeq"],
                         publication_id=h["publicationId"], saved_at=h.get("createdAt",0),
                         map_revision=h["assetRevision"], sync_state=state)
    result.total_count = len(result.items)
    return result


def dispatch(node, req, pb, connected=None):
    try:
        if not req.paged or req.map_contract_version != 1 or str(uuid.UUID(req.request_id)) != req.request_id:
            raise ValueError("目录请求无效")
        if req.history_map_id:
            return split(pb, history(node,req,pb,connected), req.request_id)
        data, _, _ = node.handle_map_catalog_request(req.SerializeToString(), paged=True)
        return split(pb, pb.MapCatalogResponse.FromString(data), req.request_id)
    except Exception as exc:
        return [pb.MapCatalogResponse(result=pb.RESULT_FAILED, message=str(exc)[:256],
                request_id=req.request_id[:64], page_count=1, history_map_id=req.history_map_id[:256])]
