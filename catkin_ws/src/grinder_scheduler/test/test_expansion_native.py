"""Native worker integration. Only runs against an already installed binary."""
import json
from pathlib import Path
import unittest

import cv2
import numpy as np
from grinder_scheduler.expansion_candidate import run_native
from grinder_scheduler.expansion_worker import executable
from grinder_scheduler.map_publications import _atomic_json
from expansion_reference import candidate
import test_expansion_validation as fixtures


def test_package_has_no_script_backend():
    root = Path(__file__).resolve().parents[2]/"localization"/"Super-LIO"/"src"
    assert (root/"super_lio/src/expansion/candidate.cpp").is_file()
    assert not list(root.rglob("*.py"))
    assert not list(root.rglob("*.pyi"))
    cmake = (root/"super_lio/CMakeLists.txt").read_text()
    assert "pybind11" not in cmake and "PythonLibs" not in cmake


def test_missing_native_worker_fails_closed(monkeypatch):
    import pytest
    monkeypatch.setenv("CMAKE_PREFIX_PATH","")
    with pytest.raises(RuntimeError, match="missing_expansion_worker"):
        executable("candidate")


class Native(unittest.TestCase):
    setUp = fixtures.Validation.setUp
    record = fixtures.Validation.record

    def test_native_matches_reference(self):
        try:
            executable("candidate")
        except RuntimeError:
            self.skipTest("requires installed super_lio_expansion_candidate")
        self.record()
        ref = self.out.parent/"ref"
        results = []
        for work, worker in [(ref,candidate.build),(self.out,run_native)]:
            work.mkdir()
            request = dict(schema=1, job=work.name, map="m", parent="v1", assets=str(self.base),
                revision=self.session["map_revision"], segments=[str(self.capture)])
            _atomic_json(work/"geometry-request.json", request)
            worker(work, request)
            results.append(json.loads((work/"geometry.json").read_bytes())["result"])
        for key in ("segments","points","fixed_frame_verified","geometry_verified","base"):
            self.assertEqual(results[0][key],results[1][key])
        for name in ("plan_map.pcd","loc_map.pcd"):
            def rows(root):
                return np.frombuffer((root/name).read_bytes().split(b"DATA binary\n")[1],dtype="<f4")
            np.testing.assert_allclose(rows(ref/"bundle"), rows(self.out/"bundle"), atol=1e-5)
            np.testing.assert_array_equal(rows(self.base),rows(self.out/"bundle")[:self.points.size])
        np.testing.assert_array_equal(cv2.imread(str(ref/"bundle/map.pgm"),0),
                                      cv2.imread(str(self.out/"bundle/map.pgm"),0))


def test_native_publication_and_rollback(monkeypatch):
    """Run the same two business flows with the installed C++ worker."""
    import pytest
    import test_expansion_sessions as sessions
    from grinder_scheduler.expansion_candidate import build
    try:
        executable("candidate")
    except RuntimeError:
        pytest.skip("requires installed super_lio_expansion_candidate")
    monkeypatch.setattr(sessions, "build", build)
    for case in ("test_automatic_acceptance_and_hot_switch", "test_seal_stash_review_and_boot"):
        sessions.Sessions(case).debug()
