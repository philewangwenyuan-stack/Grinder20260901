"""Linux offline tests, no systemd or ROS hardware."""
import io
import json
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import grinder_release as r


class HealthTests(unittest.TestCase):
    @patch.object(r.time, 'sleep')
    @patch.object(r, 'run')
    def test_requires_three_consecutive_responses(self, run, sleep):
        responses = iter([True, False, True, True, True])

        def check(*args, **kwargs):
            if args[0] == 'bash' and not next(responses):
                raise subprocess.CalledProcessError(1, args)

        run.side_effect = check
        r.start_checked()
        self.assertEqual(sleep.call_count, 4)
        self.assertEqual(list(responses), [])

    @patch.object(r.time, 'monotonic', side_effect=[0, 91])
    @patch.object(r, 'run')
    def test_timeout(self, run, clock):
        with self.assertRaisesRegex(RuntimeError, 'health'):
            r.start_checked()


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)
        self.live = self.base / 'Grinder'
        self.releases = self.base / 'releases'
        self.releases.mkdir()
        self.key = self.base / 'private'
        self.pub = self.base / 'public'
        r.run('openssl', 'genrsa', '-out', self.key, '2048', stderr=subprocess.DEVNULL)
        r.run('openssl', 'rsa', '-in', self.key, '-pubout', '-out', self.pub, stderr=subprocess.DEVNULL)
        self.cfg = r.WS / 'src/grinder_scheduler/config/scheduler.yaml'
        self.put(self.live / self.cfg, 'site')
        self.put(self.live / self.cfg.with_name('scheduler.local.yaml'), 'local')
        self.put(self.live / r.WS / 'devel/setup.bash', '')
        self.put(self.live / 'maps/demo', 'map')
        self.put(self.live / r.LIVOX / 'config/MID360s_config.json', 'site config')
        self.put(self.live / r.LIVOX / 'launch_ROS1/msg_MID360s.launch', 'site launch')
        for name in ('inactive', 'start_checked', 'preflight'):
            mock = patch.object(r, name)
            setattr(self, name, mock.start())
            self.addCleanup(mock.stop)

    def put(self, file, value):
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(value)

    def bundle(self, name, abi=None):
        root = self.base / name
        for path in r.REQUIRED:
            self.put(root / r.WS / path, 'test')
        self.put(root / self.cfg, 'default')
        self.put(root / r.SERVICE, 'signed service')
        self.put(root / r.CHASSIS, 'port: /dev/ttyS1\nbaudrate: 19200\n')
        self.put(root / r.NAV, '<launch><node pkg="move_base"></node></launch>')
        self.put(root / r.LIVOX / 'config/MID360s_config.json', json.dumps({
            'Mid360s': {'host_net_info': [{}]}, 'lidar_configs': [{}]}))
        self.put(root / r.LIVOX / 'launch_ROS1/msg_MID360s.launch', 'launch')
        self.put(root / r.MST / '_mst27_cpp.test.so', 'test')
        self.put(root / r.MANIFEST, json.dumps(dict(version=name, abi=abi or r.abi(),
            profile='mid360s-release-v1', path=str(self.releases / name))))
        output = self.base / (name + '.tar.gz')
        r.pack(root, output, self.key)
        return output

    def blank_board(self):
        self.live.rename(self.base / 'unused')
        return r.device_settings('192.168.1.50', '192.168.1.178', '/dev/ttyS3', 57600, '')

    def test_first_upgrade_rollback(self):
        device = self.blank_board()
        r.activate(self.base, self.bundle('first'), self.pub, device=device)
        self.assertIn('baudrate: 57600', (self.live / r.CHASSIS).read_text())
        self.assertIn('libjemalloc.so.2', (self.live / r.NAV).read_text())
        self.assertTrue((self.live / 'maps/grinder_map.yaml').exists())
        self.assertIn('192.168.1.178', (self.live / r.LIVOX / 'config/MID360s_config.json').read_text())
        with self.assertRaisesRegex(ValueError, 'No earlier'):
            r.activate(self.base)
        self.put(self.live / 'maps/demo', 'keep')
        self.put(self.live / self.cfg, 'field')
        r.activate(self.base, self.bundle('second'), self.pub)
        self.assertEqual((self.live / self.cfg).read_text(), 'field')
        r.activate(self.base)
        self.assertEqual(self.live.resolve(), self.releases / 'first')
        self.assertEqual((self.live / 'maps/demo').read_text(), 'keep')

    def test_identical_package_on_existing_and_blank_boards(self):
        package = self.bundle('fleet')
        r.activate(self.base, package, self.pub)
        self.assertEqual((self.live / self.cfg).read_text(), 'site')
        self.live.unlink()
        self.releases.rename(self.base / 'previous-device')
        self.releases.mkdir()
        device = r.device_settings('192.168.1.50', '192.168.1.199', '/dev/ttyS3', 19200, '')
        r.activate(self.base, package, self.pub, device=device)
        self.assertEqual((self.live / self.cfg).read_text(), 'default')
        self.assertIn('192.168.1.199', (self.live / r.LIVOX / 'config/MID360s_config.json').read_text())

    def test_backend_bundles_sonames(self):
        lib = self.base / r.WS / 'devel/lib'
        lib.mkdir(parents=True)
        backend = self.base / 'libgtsam.so.4.2.2'
        self.put(backend, 'gtsam')
        report = ('libgtsam.so.4 => ' + str(backend) + ' (0x00)\n'
                  'libfast_gicp.so => ' + str(backend) + ' (0x00)\n'
                  'libc.so.6 => /lib/libc.so.6 (0x00)')
        with patch.object(r.subprocess, 'check_output', return_value=report):
            r.bundle_backend(self.base)
        self.assertEqual({p.name for p in lib.iterdir()}, {'libgtsam.so.4', 'libfast_gicp.so'})

    def test_blank_health_failure_allows_retry(self):
        device = self.blank_board()
        bundle = self.bundle('first')
        self.start_checked.side_effect = RuntimeError('health')
        with patch.object(r, 'run', side_effect=lambda *a, **kw:
                          None if a[0] == 'sudo' else subprocess.run(a, check=True, **kw)):
            with self.assertRaisesRegex(RuntimeError, 'health'):
                r.activate(self.base, bundle, self.pub, device=device)
        self.assertFalse(self.live.is_symlink())
        self.assertFalse((self.releases / 'first').exists())
        self.start_checked.side_effect = None
        r.activate(self.base, bundle, self.pub, device=device)

    def test_bootstrap(self):
        self.blank_board()
        opts = SimpleNamespace(host_ip='192.168.1.50', lidar_ip='192.168.1.178',
                               port='/dev/ttyS3', baud=57600, indicator='', public_key=self.pub,
                               bundle=self.bundle('init-test'), preinstalled=False)
        commands = []

        def execute(*args, **kwargs):
            if args[0] != 'sudo':
                return subprocess.run(args, check=True, **kwargs)
            commands.append(args)
            if args[-1] == r.CONFIG:
                self.assertIn('START_INDICATOR=0', args[-2].read_text())
                self.assertIn('AUTOSTART=0', args[-2].read_text())

        with patch.object(r, 'run', side_effect=execute), patch.object(r, 'PUBLIC', self.base / 'trust'), \
                patch.object(r, 'CONFIG', self.base / 'startup'), patch.object(r, 'DEVICE', self.base / 'device'), \
                patch.object(r, 'platform_version', return_value='20.04'), \
                patch.object(r.subprocess, 'call', return_value=0):
            r.initialize(self.base, opts, 'ztl')
            self.assertTrue(any('apt-get' in cmd for cmd in commands))
            self.assertFalse(any('cmake' in cmd or 'catkin_make' in cmd for cmd in commands))
            commands.clear()
            opts.bundle.write_bytes(b'bad')
            with self.assertRaises(subprocess.CalledProcessError):
                r.initialize(self.base, opts, 'ztl')
            self.assertEqual(commands, [])

    def test_upgrade_then_rollback(self):
        for name in ('one', 'two'):
            r.activate(self.base, self.bundle(name), self.pub)
            self.assertEqual(self.live.resolve(), self.releases / name)
            self.assertEqual((self.live / self.cfg).read_text(), 'site')
            self.assertEqual((self.live / self.cfg.with_name('scheduler.local.yaml')).read_text(), 'local')
            self.assertEqual((self.live / 'maps/demo').read_text(), 'map')
        self.put(self.live / 'catkin_ws/logs/new', 'log')
        for name in ('one', 'original'):
            r.activate(self.base)
            self.assertEqual(self.live.resolve(), self.releases / name)
            self.assertEqual((self.live / 'catkin_ws/logs/new').read_text(), 'log')
        with self.assertRaises(ValueError):
            r.activate(self.base)

    def test_failure(self):
        for name in ('one', 'two'):
            old = self.live.resolve()
            bundle = self.bundle(name)
            self.start_checked.side_effect = RuntimeError('health')
            with patch.object(r, 'run', wraps=r.run) as runner:
                runner.side_effect = lambda *a, **kw: None if a[0] == 'sudo' else subprocess.run(a, check=True, **kw)
                with self.assertRaisesRegex(RuntimeError, 'health'):
                    r.activate(self.base, bundle, self.pub)
                runner.assert_called_with('sudo', '-n', 'systemctl', 'stop', 'grinder.service', timeout=45)
            self.assertEqual(self.live.resolve(), old)
            self.assertEqual((self.live / 'maps/demo').read_text(), 'map')
            if name == 'one':
                self.start_checked.side_effect = None
                r.activate(self.base, self.bundle('good'), self.pub)

    def test_verify_and_preflight_failure(self):
        bundle = self.bundle('checked')
        r.unpack(bundle, self.releases, self.pub, verify_only=True)
        self.assertFalse((self.releases / 'checked').exists())
        self.preflight.side_effect = RuntimeError('config')
        with self.assertRaisesRegex(RuntimeError, 'config'):
            r.activate(self.base, bundle, self.pub)
        self.assertFalse(self.live.is_symlink())
        self.assertFalse((self.releases / 'checked').exists())
        self.start_checked.assert_not_called()

    def test_livox(self):
        new = self.base / 'new'
        config = r.LIVOX / 'config/MID360s_config.json'
        launch = r.LIVOX / 'launch_ROS1/msg_MID360s.launch'
        for file in (config, launch):
            self.put(new / file, 'default')
            self.put(self.live / file, 'device')
        r.preserve(self.live, new, self.live)
        self.assertEqual((new / config).read_text(), 'device')
        self.assertEqual((new / launch).read_text(), 'device')

    def test_reject(self):
        bundle = self.bundle('wrong', {'arch': 'invalid'})
        with self.assertRaises(ValueError):
            r.activate(self.base, bundle, self.pub)
        with bundle.open('ab') as stream:
            stream.write(b'tampered')
        with self.assertRaises(subprocess.CalledProcessError):
            r.activate(self.base, bundle, self.pub)
        with tarfile.open(bundle, 'w:gz') as archive:
            archive.addfile(tarfile.TarInfo('../escape'), io.BytesIO())
        r.run('openssl', 'dgst', '-sha256', '-sign', self.key, '-out', str(bundle)+'.sig', bundle)
        with self.assertRaises(ValueError):
            r.activate(self.base, bundle, self.pub)
        self.inactive.side_effect = RuntimeError('busy')
        with self.assertRaisesRegex(RuntimeError, 'busy'):
            r.activate(self.base, bundle, self.pub)
        self.assertFalse(self.live.is_symlink())
        self.assertFalse((self.releases / 'escape').exists())
        self.start_checked.assert_not_called()


if __name__ == '__main__':
    unittest.main()
