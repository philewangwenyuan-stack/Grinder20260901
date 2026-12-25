import json
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from grinder_scheduler.expansion_acceptance import seam_checks
from grinder_scheduler.map_trial import Trial
from grinder_scheduler.map_restore import qualified


def test_seams_reject_parallel_wall_and_disjoint_segments():
    points = np.random.RandomState(5).uniform(0, 5, (100, 3))
    points[:,0] = 1
    assert seam_checks([points,points])[0] == [0.,0.]
    for shift in (.15, 4.):
        with pytest.raises(ValueError):
            seam_checks([points,points+[shift,0,0]])
    assert not qualified(dict(state="qualified",publishable=True,segments=["a"],
                              controls_verified=True,localization_verified=True,fixed_frame_verified=True))


def test_trial_requires_distinct_fresh_ready_samples(tmp_path):
    trial = Trial("m", tmp_path/"installed.json", dict(asset="rev"))
    t = trial.started
    ready = dict(map_id="m",map_revision="rev",ready=True,quality_valid=True,state="READY")
    for i in range(30):
        assert trial.observe(t+.1,t,ready) == "waiting"
    assert trial.observe(t+.9,t,ready) == "waiting"
    for i in range(10):
        now = t+1+i*.2
        assert trial.observe(now,now,ready) == "waiting"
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
