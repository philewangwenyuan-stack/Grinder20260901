"""Real paired TCP admission and safety tests; never connects to ROS or hardware."""
import socket
import ssl
import tempfile
from datetime import datetime, timedelta, timezone
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'catkin_ws/src/grinder_scheduler/src'))
from grinder_scheduler.channel_sessions import ChannelSessions, BulkBudget
from grinder_scheduler.manual_delivery import ManualDelivery, is_manual_stop
from grinder_scheduler.sl_linka_adapter import SlLinkAServer
from grinder_scheduler.metrics_registry import MetricsRegistry


class SessionTest(unittest.TestCase):
    def test_exclusive_recovery_and_stale_finish(self):
        clock = [0.0]
        sessions = ChannelSessions(clock=lambda: clock[0])
        a, b, control, replacement = [object() for _ in range(4)]
        okay, token, _ = sessions.attach('data', a)
        self.assertTrue(okay)
        self.assertFalse(sessions.attach('data', b)[0])
        self.assertFalse(sessions.attach('control', b, 'wrong')[0])
        self.assertTrue(sessions.attach('control', control, token)[0])
        self.assertTrue(sessions.attach('data', replacement, token)[0])
        sessions.detach(a)
        self.assertTrue(sessions.valid('data', replacement))
        self.assertTrue(sessions.valid('control', control))
        clock[0] = 3.01
        self.assertCountEqual([replacement, control], sessions.expire())
        self.assertFalse(sessions.attach('data', a, token)[0])
        self.assertTrue(sessions.attach('data', b)[0])

    def test_legacy_readonly_cannot_bind_control(self):
        sessions = ChannelSessions()
        accepted, token, _ = sessions.attach('data', object(), legacy=True)
        self.assertTrue(accepted)
        self.assertFalse(sessions.attach('control', object(), token)[0])

    def test_bulk_is_bounded_and_cancelable(self):
        budget = BulkBudget(rate=8192, manual_rate=4096, burst=4096)
        start = time.monotonic()
        budget.consume(8192, lambda: True)
        self.assertGreaterEqual(time.monotonic() - start, .45)
        with self.assertRaises(ConnectionError):
            budget.consume(1, lambda: False)


class PairedTcpTest(unittest.TestCase):
    def setUp(self):
        self.addCleanup(patch.stopall)
        patch('grinder_scheduler.sl_linka_adapter.rospy', None).start()
        owner = self
        self.outputs = []
        self.commands = []
        self.generation = 0
        self.captured = threading.Event()
        self.entered, self.release = threading.Event(), threading.Event()
        self.addCleanup(self.release.set)
        class Handler:
            delivery = ManualDelivery()
            def begin_manual_session(self, session): self.delivery.begin(session)
            def cancel_manual_session(self, session):
                if self.delivery.invalidate(session): owner.outputs.append(0)
            def capture_control_generation(self):
                owner.captured.set()
                return owner.generation
            def capture_stop_generation(self, session):
                self.cancel_manual_session(session)
                owner.generation += 1
                return owner.generation
            def is_control_session_current(self, session): return self.delivery.session is session
            def capture_manual_ticket(self, session, request, received):
                stop = is_manual_stop(request.manual_drive, owner.server.pb)
                return self.delivery.capture(session, received, .5, stop), stop
            def handle_control_command(self, payload, parsed_request=None, manual_ticket=None, connection_valid=None, **kw):
                pb = owner.server.pb
                if connection_valid() and (manual_ticket is None or self.delivery.valid(manual_ticket)):
                    if parsed_request.HasField('manual_drive'):
                        owner.outputs.append(parsed_request.manual_drive.speed_ratio)
                response = pb.ControlCommandResponse(result=pb.RESULT_SUCCESS)
                return response.SerializeToString(), pb.MSG_ID_CONTROL_COMMAND_RESPONSE, pb.COMP_CONTROL
            def handle_task_command(self, payload, **kw):
                pb = owner.server.pb
                valid = kw.get('control_generation') in (None, owner.generation)
                if valid: owner.commands.append(pb.TaskCommand.FromString(payload).command)
                return pb.TaskCommandResponse(result=pb.RESULT_SUCCESS if valid else pb.RESULT_FAILED).SerializeToString(), pb.MSG_ID_TASK_COMMAND_RESPONSE, pb.COMP_SCHEDULER
            def handle_settings_read_request(self, payload):
                owner.entered.set()
                owner.release.wait(2)
                pb = owner.server.pb
                return b'', pb.MSG_ID_SETTINGS_READ_RESPONSE, pb.COMP_SYSTEM
            def handle_log_archive_request(self, payload):
                pb = owner.server.pb
                request = pb.LogArchiveRequest.FromString(payload)
                return pb.LogArchiveResponse(request_id=request.request_id)
            def build_device_status_report(self): raise RuntimeError('No periodic status in fixture')
        self.metrics = MetricsRegistry()
        self.server = SlLinkAServer(str(ROOT/'third_party/sl_linka/sdk/python'), '127.0.0.1', 0,
                                   Handler(), control_port=0, metrics_registry=self.metrics)
        self.server.start()
        self.addCleanup(self.server.stop)
        self.pb = self.server.pb
        self.parsers = {}
        self.sequence = 0

    def test_mutual_tls_requires_client_cert_on_both_channels(self):
        try:
            from cryptography import x509
            from cryptography.hazmat.backends import default_backend
            from cryptography.hazmat.primitives import hashes, serialization
            from cryptography.hazmat.primitives.asymmetric import ec
            from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID
        except ImportError:
            self.skipTest("cryptography is required to issue temporary test certificates")

        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            now = datetime.now(timezone.utc)

            def issue(name, issuer=None, usage=None):
                key = ec.generate_private_key(ec.SECP256R1(), default_backend())
                subject = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, name)])
                issuer_name, issuer_key = issuer if issuer else (subject, key)
                certificate = (x509.CertificateBuilder().subject_name(subject).issuer_name(issuer_name)
                               .public_key(key.public_key()).serial_number(x509.random_serial_number())
                               .not_valid_before(now - timedelta(minutes=1))
                               .not_valid_after(now + timedelta(hours=1))
                               .add_extension(x509.BasicConstraints(ca=issuer is None, path_length=None), critical=True))
                if usage is not None:
                    certificate = certificate.add_extension(x509.ExtendedKeyUsage([usage]), critical=False)
                if usage == ExtendedKeyUsageOID.SERVER_AUTH:
                    certificate = certificate.add_extension(
                        x509.SubjectAlternativeName([x509.DNSName("localhost")]), critical=False)
                (root / (name + ".pem")).write_bytes(certificate.sign(issuer_key, hashes.SHA256(), default_backend()).public_bytes(
                    serialization.Encoding.PEM))
                (root / (name + ".key")).write_bytes(key.private_bytes(
                    serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
                return subject, key

            ca = issue("ca")
            issue("board", ca, ExtendedKeyUsageOID.SERVER_AUTH)
            issue("tablet", ca, ExtendedKeyUsageOID.CLIENT_AUTH)

            self.server.stop()
            self.server = SlLinkAServer(str(ROOT/'third_party/sl_linka/sdk/python'), '127.0.0.1', 0,
                self.server._handler, control_port=0, tls={
                    'certfile': str(root/'board.pem'), 'keyfile': str(root/'board.key'), 'client_ca': str(root/'ca.pem'),
                })
            self.server.start()
            self.addCleanup(self.server.stop)
            anonymous = ssl.create_default_context(cafile=str(root/'ca.pem'))
            authenticated = ssl.create_default_context(cafile=str(root/'ca.pem'))
            authenticated.load_cert_chain(str(root/'tablet.pem'), str(root/'tablet.key'))

            for control in (False, True):
                address = self.server._listeners[int(control)].server_address
                with socket.create_connection(address, timeout=2) as peer:
                    try:
                        with anonymous.wrap_socket(peer, server_hostname='localhost') as client:
                            self.assertEqual(b'', client.recv(1))
                    except ssl.SSLError:
                        pass
            with socket.create_connection(self.server._listeners[0].server_address, timeout=2) as raw_data:
                with authenticated.wrap_socket(raw_data, server_hostname='localhost') as data:
                    self.parsers[data] = self.server.SlFrameParser()
                    opened = self.handshake(data)
                    self.assertEqual(self.pb.RESULT_SUCCESS, opened.result)
                    with socket.create_connection(self.server._listeners[1].server_address, timeout=2) as raw_control:
                        with authenticated.wrap_socket(raw_control, server_hostname='localhost') as control:
                            self.parsers[control] = self.server.SlFrameParser()
                            bound = self.handshake(control, control=True, token=opened.token)
                            self.assertEqual(self.pb.RESULT_SUCCESS, bound.result)
                            self.assertTrue(bound.control_ready)

    def connect(self, control=False):
        peer = socket.create_connection(self.server._listeners[int(control)].server_address, timeout=1)
        self.addCleanup(peer.close)
        self.parsers[peer] = self.server.SlFrameParser()
        return peer

    def send(self, peer, msg_id, message):
        self.sequence += 1
        frame = self.server.SlFrame(version=self.server.SL_PROTOCOL_VERSION, flags=0,
            seq=self.sequence, ack_seq=0, src_id=self.pb.DEVICE_APP, dst_id=self.pb.DEVICE_LOWER,
            comp_id=self.pb.COMP_CONTROL, msg_id=msg_id, payload=message.SerializeToString())
        peer.sendall(frame.pack())
        return self.sequence

    def receive(self, peer, ack):
        until = time.monotonic() + 1
        while time.monotonic() < until:
            for frame in self.parsers[peer].parse(peer.recv(8192)):
                if frame.ack_seq == ack: return frame
        self.fail('No response')

    def handshake(self, peer, control=False, token='', version=0, capabilities=0):
        pb = self.pb
        request = pb.ChannelSessionRequest(action=pb.CHANNEL_SESSION_BIND if control else pb.CHANNEL_SESSION_OPEN,
            role=pb.CHANNEL_ROLE_CONTROL if control else pb.CHANNEL_ROLE_DATA, token=token)
        if version:
            request.map_contract_version = version
            request.map_capabilities = capabilities
        ack = self.send(peer, pb.MSG_ID_CHANNEL_SESSION_REQUEST, request)
        return pb.ChannelSessionResponse.FromString(self.receive(peer, ack).payload)

    def test_directory_pages_keep_identity_and_request_sequence(self):
        import uuid
        pb = self.pb
        peer = self.connect()
        hello = self.handshake(peer, version=1, capabilities=1023)
        self.assertTrue(hello.map_capabilities & 512)
        request = pb.MapCatalogRequest(request_id=str(uuid.uuid4()), map_contract_version=1, paged=True)
        def listing(payload, paged=False):
            self.assertTrue(paged)
            self.assertEqual(request, pb.MapCatalogRequest.FromString(payload))
            catalog = pb.MapCatalogResponse(map_contract_version=1, result=pb.RESULT_SUCCESS,
                total_count=3, device_id="D", project_id="P")
            for index in range(3):
                catalog.items.add(map_id=str(index), publish_seq=index+1, thumbnail_image_b64="A"*34000)
            return catalog.SerializeToString(),pb.MSG_ID_MAP_CATALOG_RESPONSE,pb.COMP_SCHEDULER

        self.server._handler.handle_map_catalog_request = listing
        ack = self.send(peer, pb.MSG_ID_MAP_CATALOG_REQUEST, request)
        for index in range(3):
            page = pb.MapCatalogResponse.FromString(self.receive(peer, ack).payload)
            self.assertEqual((index,3,request.request_id,"D","P"),
                             (page.page_index,page.page_count,page.request_id,page.device_id,page.project_id))
            self.assertEqual(index+1,page.items[0].publish_seq)

    def test_catalog_contract(self):
        response = self.handshake(self.connect(), version=1, capabilities=7)
        self.assertEqual((1, 3), (response.map_contract_version, response.map_capabilities))

    def test_old_expansion_client_cannot_negotiate_publication(self):
        from types import SimpleNamespace
        self.server._handler._expansion = SimpleNamespace(publication=True)
        reply = self.handshake(self.connect(), version=1, capabilities=63)
        self.assertEqual(24, reply.map_capabilities & 120)

    def test_recheck_and_publication_require_new_contract(self):
        from types import SimpleNamespace
        self.server._handler._expansion = SimpleNamespace(publication=True)
        reply = self.handshake(self.connect(), version=1, capabilities=127)
        self.assertEqual(120, reply.map_capabilities & 120)

    def test_hot_expansion_requires_extended_client(self):
        from types import SimpleNamespace
        self.server._handler._expansion = SimpleNamespace(publication=True,hot=True)
        reply = self.handshake(self.connect(), version=1, capabilities=127)
        self.assertEqual(0, reply.map_capabilities & 504)

    def test_hot_expansion_negotiates_runtime_switch(self):
        from types import SimpleNamespace
        self.server._handler._expansion = SimpleNamespace(publication=True,hot=True)
        reply = self.handshake(self.connect(), version=1, capabilities=511)
        self.assertEqual(504, reply.map_capabilities & 504)

    def test_unknown_contract_is_legacy(self):
        response = self.handshake(self.connect(), version=2, capabilities=1)
        self.assertEqual((0, 0), (response.map_contract_version, response.map_capabilities))

    def pair(self):
        data = self.connect()
        response = self.handshake(data)
        self.assertEqual(self.pb.RESULT_SUCCESS, response.result)
        control = self.connect(True)
        self.assertEqual(self.pb.RESULT_SUCCESS, self.handshake(control, True, response.token).result)
        return data, control, response.token

    def moving(self):
        request = self.pb.ControlCommand()
        request.manual_drive.speed_ratio = .5
        request.manual_drive.motion = self.pb.MANUAL_MOTION_FORWARD
        return request

    def test_blocked_data_and_intruder_do_not_interrupt_control(self):
        data, control, token = self.pair()
        self.send(data, self.pb.MSG_ID_SETTINGS_READ_REQUEST, self.pb.SettingsReadRequest())
        self.assertTrue(self.entered.wait(1))
        foreign = self.connect()
        self.assertEqual(self.pb.RESULT_BUSY, self.handshake(foreign).result)
        probe = self.connect()
        probe.close()
        ack = self.send(control, self.pb.MSG_ID_CONTROL_COMMAND, self.moving())
        self.assertEqual(self.pb.MSG_ID_CONTROL_COMMAND_RESPONSE, self.receive(control, ack).msg_id)
        self.assertEqual(.5, self.outputs[-1])
        self.assertTrue(self.server.sessions.control_ready())

    def test_disconnect_stops_manual_and_recovery_rejects_old_finish(self):
        data, control, token = self.pair()
        ack = self.send(control, self.pb.MSG_ID_CONTROL_COMMAND, self.moving())
        self.receive(control, ack)
        replacement = self.connect(True)
        self.handshake(replacement, True, token)
        control.close()
        ack = self.send(replacement, self.pb.MSG_ID_CONTROL_COMMAND, self.moving())
        self.receive(replacement, ack)
        self.assertEqual(.5, self.outputs[-1])
        replacement.shutdown(socket.SHUT_RDWR)
        until = time.monotonic() + 1
        while self.outputs[-1] != 0 and time.monotonic() < until: time.sleep(.01)
        self.assertEqual(0, self.outputs[-1])

    def test_manual_timeout_does_not_release_data_owner(self):
        data, control, token = self.pair()
        ack = self.send(control, self.pb.MSG_ID_CONTROL_COMMAND, self.moving())
        self.receive(control, ack)
        time.sleep(.75)
        self.assertEqual(.5, self.outputs[-1])
        self.assertTrue(self.server.sessions.control_ready())
        time.sleep(.45)
        self.assertEqual(0, self.outputs[-1])
        self.assertFalse(self.server.sessions.control_ready())
        self.assertEqual(self.pb.RESULT_BUSY, self.handshake(self.connect()).result)
        event = self.wait_close('manual_receive_timeout')
        self.assertEqual('control', event['role'])
        self.assertGreaterEqual(event['manual_age_ms'], 1000)
        self.assertEqual(ack, event['manual_seq'])
        self.assertEqual(1, self.metrics.snapshot()['counters']['channel_control_close_manual_receive_timeout'])

    def wait_close(self, reason):
        until = time.monotonic() + 1
        while time.monotonic() < until:
            for event in self.metrics.snapshot()['events']:
                if event['name'] == 'channel_close' and event['fields']['reason'] == reason:
                    return event['fields']
            time.sleep(.01)
        self.fail('Missing attributed close: ' + reason)

    def test_eof_records_one_close_and_clears_motion(self):
        _, control, _ = self.pair()
        ack = self.send(control, self.pb.MSG_ID_CONTROL_COMMAND, self.moving())
        self.receive(control, ack)
        control.shutdown(socket.SHUT_RDWR)
        event = self.wait_close('peer_eof')
        self.assertEqual('control', event['role'])
        self.assertEqual(0, self.outputs[-1])
        self.assertEqual(ack, event['rx_seq'])
        closes = [e for e in self.metrics.snapshot()['events']
                  if e['name'] == 'channel_close' and e['fields']['connection_id'] == event['connection_id']]
        self.assertEqual(1, len(closes))
        self.assertNotIn('token', event)

    def test_send_timeout_is_attributed_and_role_metrics_are_separate(self):
        _, control, _ = self.pair()
        with patch('grinder_scheduler.sl_linka_adapter.send_with_deadline', side_effect=socket.timeout('fixture')):
            self.send(control, self.pb.MSG_ID_CONTROL_COMMAND, self.moving())
            event = self.wait_close('send_deadline')
        self.assertEqual('control', event['role'])
        self.assertEqual(type(socket.timeout()).__name__, event['error_type'])
        self.assertIsNotNone(event['write_age_ms'])
        self.assertEqual(self.pb.MSG_ID_CONTROL_COMMAND_RESPONSE, event['tx_msg'])
        self.assertEqual(0, self.outputs[-1])
        hist = self.metrics.snapshot()['histograms']
        for role in ('data', 'control'):
            self.assertGreater(hist['channel_' + role + '_wire_wait_ms']['count'], 0)
            self.assertGreater(hist['channel_' + role + '_socket_send_ms']['count'], 0)

    def test_blocked_heartbeat_write_does_not_block_receiving_motion_or_stop(self):
        _, control, _ = self.pair()
        from grinder_scheduler.socket_io import send_with_deadline
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)

        def slow_send(peer, payload, timeout, is_open, **kwargs):
            entered.set()
            release.wait(1)
            return send_with_deadline(peer, payload, timeout, is_open, **kwargs)

        with patch('grinder_scheduler.sl_linka_adapter.send_with_deadline', side_effect=slow_send):
            heartbeat = self.pb.ChannelSessionRequest(action=self.pb.CHANNEL_SESSION_HEARTBEAT,
                                                      role=self.pb.CHANNEL_ROLE_CONTROL)
            self.send(control, self.pb.MSG_ID_CHANNEL_SESSION_REQUEST, heartbeat)
            try:
                self.assertTrue(entered.wait(1))
                self.send(control, self.pb.MSG_ID_CONTROL_COMMAND, self.moving())
                until = time.monotonic() + .3
                while .5 not in self.outputs and time.monotonic() < until:
                    time.sleep(.005)
                self.assertIn(.5, self.outputs, 'Heartbeat TX blocked manual receive')
                self.send(control, self.pb.MSG_ID_CONTROL_COMMAND, self.pb.ControlCommand(
                    manual_drive=self.pb.ManualDriveControl(speed_ratio=0)))
                until = time.monotonic() + .3
                while self.outputs[-1] != 0 and time.monotonic() < until:
                    time.sleep(.005)
                self.assertEqual(0, self.outputs[-1], 'Heartbeat TX blocked stop receive')
                self.assertTrue(self.server.sessions.control_ready())
            finally:
                release.set()

    def test_data_control_and_control_bulk_are_rejected(self):
        data, control, token = self.pair()
        ack = self.send(data, self.pb.MSG_ID_CONTROL_COMMAND, self.moving())
        response = self.pb.ControlCommandResponse.FromString(self.receive(data, ack).payload)
        self.assertEqual(self.pb.RESULT_UNSUPPORTED, response.result)
        ack = self.send(control, self.pb.MSG_ID_MAP_REQUEST, self.pb.MapRequest())
        response = self.pb.ChannelSessionResponse.FromString(self.receive(control, ack).payload)
        self.assertEqual(self.pb.RESULT_UNSUPPORTED, response.result)
        self.assertNotIn(.5, self.outputs)

    def test_log_export_routes_only_on_paired_data_and_has_its_own_queue(self):
        data, control, _ = self.pair()
        pb = self.pb
        self.send(data, pb.MSG_ID_SETTINGS_READ_REQUEST, pb.SettingsReadRequest())
        self.assertTrue(self.entered.wait(1))
        request = pb.LogArchiveRequest(request_id="download-test")
        data_ack = self.send(data, pb.MSG_ID_LOG_ARCHIVE_REQUEST, request)
        control_ack = self.send(control, pb.MSG_ID_LOG_ARCHIVE_REQUEST, request)
        allowed = self.receive(data, data_ack)
        self.assertEqual(allowed.msg_id, pb.MSG_ID_LOG_ARCHIVE_RESPONSE)
        self.assertEqual(pb.LogArchiveResponse.FromString(allowed.payload).request_id, request.request_id)
        denied = pb.LogArchiveResponse.FromString(self.receive(control, control_ack).payload)
        self.assertEqual(denied.result, pb.RESULT_UNSUPPORTED)
        self.assertEqual(denied.request_id, request.request_id)
        self.release.set()

    def test_stop_cancels_start_already_waiting_in_data_queue(self):
        data, control, _ = self.pair()
        self.send(data, self.pb.MSG_ID_SETTINGS_READ_REQUEST, self.pb.SettingsReadRequest())
        self.assertTrue(self.entered.wait(1))
        old_start = self.send(data, self.pb.MSG_ID_TASK_COMMAND, self.pb.TaskCommand(command=self.pb.TASK_CMD_START))
        # Let the data receive loop capture the old generation before STOP.
        self.assertTrue(self.captured.wait(1))
        stop = self.send(control, self.pb.MSG_ID_TASK_COMMAND, self.pb.TaskCommand(command=self.pb.TASK_CMD_STOP))
        self.receive(control, stop)
        self.release.set()
        response = self.pb.TaskCommandResponse.FromString(self.receive(data, old_start).payload)
        self.assertEqual(self.pb.RESULT_FAILED, response.result)
        self.assertEqual([self.pb.TASK_CMD_STOP], self.commands)


if __name__ == '__main__': unittest.main()
