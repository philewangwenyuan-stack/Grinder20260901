"""Exercise the real report helper without starting ROS or accessing serial hardware."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest


source = Path(__file__).resolve().parents[1] / "src/grinder_scheduler/scheduler_node.py"
tree = ast.parse(source.read_text(encoding="utf-8"))
node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "SchedulerNode")
methods = [n for n in node.body if isinstance(n, ast.FunctionDef) and n.name in (
    "_chassis_connection_for_report", "_chassis_status_callback", "build_device_status_report",
)]
clock = SimpleNamespace(monotonic=lambda: 10.0, time=lambda: 100.0)
namespace = {"time": clock, "SchedulerState": SimpleNamespace(RUNNING="running", READY="ready")}
exec(compile(ast.fix_missing_locations(ast.Module(body=methods, type_ignores=[])), str(source), "exec"), namespace)


class ChassisConnectionReportTest(unittest.TestCase):
    def setUp(self):
        self.node = SimpleNamespace(last_chassis_status=None, _chassis_status_received_monotonic=None,
                                    _sync_deferred_driver_emergency=lambda: None)

    def snapshot(self):
        return namespace["_chassis_connection_for_report"](self.node)

    def test_no_sample_is_unknown(self):
        self.assertIsNone(self.snapshot())

    def test_actual_driver_disconnection_is_reported(self):
        namespace["_chassis_status_callback"](self.node, SimpleNamespace(connected=False))
        self.assertFalse(self.snapshot())

    def test_fresh_feedback_and_driver_silence(self):
        namespace["_chassis_status_callback"](self.node, SimpleNamespace(connected=True))
        self.assertTrue(self.snapshot())
        self.node._chassis_status_received_monotonic = 6.9
        self.assertFalse(self.snapshot())

    def test_new_feedback_recovers_after_timeout(self):
        self.node.last_chassis_status = SimpleNamespace(connected=True)
        self.node._chassis_status_received_monotonic = 1.0
        self.assertFalse(self.snapshot())
        namespace["_chassis_status_callback"](self.node, SimpleNamespace(connected=True))
        self.assertTrue(self.snapshot())

    def test_device_report_uses_live_disc_feedback_and_clears_stale_value(self):
        report = SimpleNamespace(disc_speed_rpm=0, position=SimpleNamespace())
        report.SerializeToString = lambda: report.disc_speed_rpm
        self.node.sl_link_server = SimpleNamespace(pb=SimpleNamespace(
            DeviceStatusReport=lambda: report, SYS_STATUS_NORMAL=0, WIFI_SUCCESS=0,
            WORK_MODE_AUTO=0, MSG_ID_DEVICE_STATUS_REPORT=0, COMP_SYSTEM=0))
        self.node.state = "running"
        self.node.last_error = ""
        self.node._chassis_connection_for_report = self.snapshot
        self.node._wheel_speed_feedback_snapshot = lambda: {"left_mps": 0, "right_mps": 0}
        self.node._pose_for_sl_link_report = lambda: {"x": 0, "y": 0, "heading_deg": 0}
        self.node._apply_localization_covariance = lambda *_: None
        self.node.last_chassis_status = SimpleNamespace(
            connected=True, enabled=True, disc_enabled=True, light_enabled=True,
            disc_speed_target=1500, disc_speed_feedback=1200)
        self.node._chassis_status_received_monotonic = 10.0
        build = namespace["build_device_status_report"]
        self.assertEqual(1200, build(self.node)[0])
        self.node._chassis_status_received_monotonic = 1.0
        report.disc_speed_rpm = 0  # Each report normally starts with a new protobuf.
        self.assertEqual(0, build(self.node)[0])


if __name__ == "__main__":
    unittest.main()
