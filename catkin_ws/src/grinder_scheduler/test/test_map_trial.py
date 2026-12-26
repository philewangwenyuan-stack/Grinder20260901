import json
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from expansion_reference.expansion_acceptance import seam_checks
from grinder_scheduler.map_trial import Trial
from grinder_scheduler.map_restore import qualified


def test_seams_reject_parallel_wall_and_disjoint_segments():
    points = np.random.RandomState(5).uniform(0, 5, (100, 3))
    points[:,0] = 1
    assert seam_checks([points,points])[0] == [0.,0.]
    assert seam_checks([points, points+[4.,0,0]], anchored=True)[0]["bounds"]
    with pytest.raises(ValueError):
        seam_checks([points, points+[.15,0,0]], anchored=True)
    for shift in (.15, 4.):
        with pytest.raises(ValueError):
            seam_checks([points,points+[shift,0,0]])
    assert not qualified(dict(state="qualified",publishable=True,segments=["a"],
                              controls_verified=True,localization_verified=True,fixed_frame_verified=True))


def test_trial_requires_distinct_fresh_ready_samples(tmp_path):
    trial = Trial("m", tmp_path/"installed.json", dict(asset="rev",base="old",operation="op"))
    t = trial.started
    ready = dict(map_id="m",map_revision="rev",ready=True,quality_valid=True,state="READY",base_only=True,base_evidence=True,observation_ns=int(t*1e9),good_frames=1,
                 parent_verified=True,parent_revision="old",parent_operation="op",parent_observation_ns=int(t*1e9))
    for i in range(30):
        assert trial.observe(t+.1,t,ready) == "waiting"
    assert trial.observe(t+.9,t,ready) == "waiting"
    for i in range(10):
        now = t+1+i*.2
        ready.update(observation_ns=int(now*1e9)-1, parent_observation_ns=int(now*1e9)-1, good_frames=2+i)
        assert trial.observe(now,now,ready) == "waiting"
    ready.update(observation_ns=int((t+3.1)*1e9)-1, parent_observation_ns=int((t+3.1)*1e9)-1, good_frames=12)
    assert trial.observe(t+3.1,t+3.1,ready) == "accept"
    assert trial.observe(t+3.2,t+3.2,dict(ready,map_revision="other")) == "rollback"
    assert trial.observe(t+4,t+4,ready) == "rollback"
    assert json.loads(trial.path.read_bytes())["failure"]


def test_rollback_waits_for_stop_and_revokes_session(tmp_path):
    trial = Trial("m", tmp_path/"installed.json", dict(asset="rev"))
    trial.reject("failure")
    trial.restore = Mock()
    node = SimpleNamespace(_map_trial=trial, _map_session=9, _map_publications=Mock(),
        _localization_status_lock=threading.Lock(), _localization_status_at=0, _localization_status={},
        _stop_expansion_drive=Mock(), _prepare_for_map_mode_switch=Mock(), _super_lio_map_root=tmp_path,
        last_chassis_status=SimpleNamespace(disc_enabled=False,disc_speed_feedback=0),
        _motion=SimpleNamespace(latched=False), _disc_evidence=Mock(),
        _chassis_connection_for_report=lambda:True, _expansion_wheels=Mock(),
        _ensure_super_lio_proxies=Mock(),_super_lio_stop_proxy=Mock(),_load_map_registry_state=Mock(),
        _current_map_id=lambda:"m", _build_offline_map_service_for_map=Mock(),
        task_config=SimpleNamespace(task_id="old"),current_path="stale",_clear_navigation_costmaps=Mock())
    node._expansion_wheels.stopped.return_value=False
    trial.tick(node)
    trial.restore.assert_not_called()
    node._expansion_wheels.stopped.return_value=True
    node._super_lio_stop_proxy.return_value.success=False
    with pytest.raises(RuntimeError):
        trial.tick(node)
    trial.restore.assert_not_called()
    assert node._map_trial is trial
    node._super_lio_stop_proxy.return_value.success=True
    trial.tick(node)
    trial.restore.assert_called_once()
    assert node._map_trial is None and node.current_path is None and node._map_session != 9
    assert node._navigation_refresh_pending and node.task_config.task_id == ""


def test_seed_requires_original_fix_fresh_and_stationary():
    from grinder_scheduler.map_trial import stationary_seed
    pose = dict(x=2.,y=-1.,heading_deg=92.,odom_available=True,odom_received_monotonic=10.,
                linear_speed_mps=0.,angular_speed_radps=0.)
    status = dict(map_id="m",map_revision="parent",quality_valid=True,base_only=True)
    node = SimpleNamespace(_localization_motion_status=lambda:(True,"",status),
                           ros_data_bridge=SimpleNamespace(get_pose=lambda:pose))
    assert stationary_seed(node,"m","parent",10.1)["heading_deg"] == 92.
    assert stationary_seed(node,"m","other",10.1) is None
    assert stationary_seed(node,"m","parent",11.) is None
    status["base_only"] = False
    assert stationary_seed(node,"m","parent",10.1) is None
    status["base_only"] = True
    pose["angular_speed_radps"] = .1
    assert stationary_seed(node,"m","parent",10.1) is None


def test_trial_never_accepts_local_tracking(tmp_path):
    trial = Trial("m",tmp_path/"installed.json",dict(asset="rev"))
    for i in range(25):
        now = trial.started+i*.2
        state=dict(map_id="m",map_revision="rev",ready=True,quality_valid=True,state="READY",base_only=False)
        assert trial.observe(now,now,state) == "waiting"


@pytest.mark.parametrize("fault",["estop","wheel","disc","disconnect"])
def test_hot_install_rechecks_after_stopping_lio(monkeypatch, fault):
    from grinder_scheduler import map_trial
    node = SimpleNamespace(_map_publications=Mock(), _map_switching=False, _super_lio_map_root="unused",
        _motion=SimpleNamespace(latched=False), _disc_evidence=Mock(), _expansion_wheels=Mock(),
        last_chassis_status=SimpleNamespace(disc_enabled=False,disc_speed_feedback=0),
        _chassis_connection_for_report=Mock(return_value=True), _stop_expansion_drive=Mock(),
        _prepare_for_map_mode_switch=Mock(), _ensure_super_lio_proxies=Mock())
    manager = SimpleNamespace(data=dict(map="B",operation="op",base="base"))
    install = Mock()
    monkeypatch.setattr(map_trial,"stationary_seed",lambda *_:None)
    monkeypatch.setattr(map_trial,"recover",install)

    def during_stop():
        if fault=="estop":
            node._motion.latched=True
        if fault=="wheel":
            node._expansion_wheels.stopped.return_value=False
        if fault=="disc":
            node.last_chassis_status.disc_speed_feedback=60
        if fault=="disconnect":
            node._chassis_connection_for_report.return_value=False
        return SimpleNamespace(success=True)
    node._super_lio_stop_proxy=during_stop
    with pytest.raises(RuntimeError):
        map_trial.hot_install(node,manager)
    assert node._map_switching
    install.assert_not_called()


def test_disc_evidence_at_two_hz_and_stale():
    from grinder_scheduler.map_expansion import DiscEvidence
    evidence=DiscEvidence()
    evidence.configure("verified_chassis_status")
    def sample(t,rpm=0):
        msg=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda:t)),
                            connected=True,disc_enabled=False,disc_speed_feedback=rpm)
        evidence.observe(msg,t,t)
    sample(1.)
    sample(1.)
    sample(1.51)
    assert not evidence.stopped(1.52)
    sample(2.02)
    assert evidence.stopped(2.55)
    assert not evidence.stopped(3.)
    sample(3.1,10)
    sample(3.6)
    assert not evidence.stopped(3.6)


def test_degraded_ready_never_allows_expansion_motion():
    from grinder_scheduler.map_expansion import drive_safe
    health=dict(quality_valid=True)
    node=SimpleNamespace(_motion=SimpleNamespace(latched=False),_disc_evidence=Mock(),
        last_chassis_status=SimpleNamespace(disc_enabled=False,disc_speed_feedback=0),
        _chassis_connection_for_report=lambda:True,_expansion_wheels=Mock(),
        _localization_motion_status=lambda:(True,"",health))
    assert drive_safe(node)
    health["quality_valid"]=False
    assert not drive_safe(node)
    health.clear()
    assert not drive_safe(node)


@pytest.mark.parametrize("failure", ["timeout", "lost", "heartbeat"])
def test_trial_records_failure_before_wheels_stop(tmp_path, failure):
    trial = Trial("m", tmp_path/"installed.json", dict(asset="rev"))
    trial.started -= 121 if failure == "timeout" else 6
    node = SimpleNamespace(last_chassis_status=None, _localization_status_lock=threading.Lock(),
        _localization_status_at=trial.started if failure=="heartbeat" else trial.started+6,
        _localization_status=dict(state="LOST" if failure=="lost" else "LOCALIZING"),
        _stop_expansion_drive=Mock(), _map_trial=trial)
    trial.tick(node)
    assert trial.reason and json.loads(trial.path.read_text())["failure"] == trial.reason
    assert node._map_trial is trial and trial.samples == 0
    node._stop_expansion_drive.assert_not_called()


def test_repeated_heartbeat_is_not_an_observation(tmp_path):
    trial=Trial("m",tmp_path/"installed.json",dict(asset="rev"))
    status=dict(map_id="m",map_revision="rev",ready=True,state="READY",base_only=True,
                quality_valid=True,base_evidence=True,observation_ns=int((trial.started+.1)*1e9),good_frames=11)
    for i in range(16):
        now=trial.started+.2*i
        assert trial.observe(now,now,status) == "waiting"
    assert trial.samples <= 1


def test_unverified_register_cannot_prove_stop():
    from grinder_scheduler.map_expansion import DiscEvidence
    disc=DiscEvidence()
    for stamp in (1.,1.5,2.):
        msg=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda:stamp)),
                            connected=True,disc_enabled=False,disc_speed_feedback=0)
        disc.observe(msg,stamp,stamp)
    assert not disc.stopped(2.)
    disc.configure("joint_state")
    for stamp in (3.,3.5,4.):
        msg.header.stamp.to_sec=lambda:stamp
        disc.observe(msg,stamp,stamp)
        disc.joint(stamp,stamp,stamp,0.)
    assert disc.stopped(4.)
    disc.joint(4.1,4.1,4.1,25.)
    assert not disc.stopped(4.1)


@pytest.mark.parametrize("case", ["idle", "unconfigured", "stale", "parked"])
def test_boot_recovery_parking_gate(monkeypatch,case):
    from test_live_map_save import SchedulerNode
    from grinder_scheduler import map_expansion
    method = SchedulerNode._recover_maps_before_startup
    listeners = []
    def subscribe(*args, **kwargs):
        listeners.append(Mock())
        return listeners[-1]
    monkeypatch.setitem(method.__globals__, "rospy", SimpleNamespace(
        Subscriber=subscribe, is_shutdown=lambda:case=="stale"))
    evidence = map_expansion.DiscEvidence()
    if case != "unconfigured":
        evidence.configure("joint_state")
    node = SimpleNamespace(_map_publications=object(), _super_lio_map_root="unused",
                           _disc_evidence=evidence, _expansion_wheels=Mock())
    if case == "parked":
        evidence.stopped = Mock(return_value=True)
        node._expansion_wheels.stopped.return_value = True
    def recover(store, root, before_install):
        if case != "idle":
            before_install()
    resume = Mock()
    if case in ("stale","unconfigured"):
        with pytest.raises(RuntimeError):
            method(node,recover,resume)
        resume.assert_not_called()
    else:
        method(node,recover,resume)
        resume.assert_called_once()
    assert len(listeners) == (0 if case in ("unconfigured","idle") else 2)
    for listener in listeners:
        listener.unregister.assert_called_once()

@pytest.mark.parametrize("invalid", [dict(parent_verified=False), dict(parent_revision="rev"),
    dict(parent_observation_ns=1), dict(parent_operation="stale")])
def test_candidate_cannot_validate_itself(tmp_path, invalid):
    trial = Trial("m",tmp_path/"installed.json",dict(asset="rev",base="old",operation="op"))
    for i in range(1,20):
        now = trial.started+i*.2
        ns = int(now*1e9)-1
        status = dict(map_id="m", map_revision="rev", ready=True, quality_valid=True,
            state="READY", base_only=True, base_evidence=True, good_frames=i, observation_ns=ns,
            parent_verified=True, parent_revision="old", parent_operation="op", parent_observation_ns=ns)
        status.update(invalid)
        assert trial.observe(now,now,status) == "waiting"
    assert trial.samples == 0


def test_wheel_freshness_includes_transport_delay():
    from grinder_scheduler.map_expansion import WheelEvidence
    wheels = WheelEvidence()
    for t in (10., 10.2, 10.4):
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda:t)),
            feedback_valid=True, target_left_wheel_speed=0, target_right_wheel_speed=0,
            feedback_left_wheel_speed=0, feedback_right_wheel_speed=0)
        wheels.observe(msg, t+100, t+.45)
    assert wheels.stopped(110.4)
    assert not wheels.stopped(110.8) and not wheels.fresh(110.8)
