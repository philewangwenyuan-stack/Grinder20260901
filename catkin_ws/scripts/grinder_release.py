#!/usr/bin/env python3
"""Offline native Noetic releases. Run as the grinder service account."""
import argparse
import ctypes
import fcntl
import ipaddress
import json
import os
from pathlib import Path
import platform
import re
import shlex
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time

ROOT = Path(__file__).resolve().parent.parent.parent
WS = Path('catkin_ws')
MST = Path('third_party/path_planner/mst27')
DATA = ('maps', 'temp', 'catkin_ws/logs', 'catkin_ws/temp', 'tools')
LIVOX = WS / 'src/drivers/ws_livox/src/livox_ros_driver2'
PUBLIC = Path('/etc/grinder/release.pub')
CONFIG = PUBLIC.parent / 'startup.conf'
DEVICE = PUBLIC.parent / 'first-install.json'
SERVICE = WS / 'scripts/grinder-service'
CHASSIS = WS / 'src/grinder_chassis_driver/config/chassis_driver.yaml'
NAV = WS / 'src/2-dnavigation-package/2dnavigation/teb_local_planner_tutorials/launch/robot_diff_drive.launch'
MANIFEST = 'release.json'
REQUIRED = ('start_grinder_super_lio_base.sh', 'devel/setup.bash',
            'devel/lib/liblayers.so', 'devel/lib/libcostmap_2d.so',
            'devel/lib/libregulated_pure_pursuit_controller.so', 'devel/lib/libcarrot_planner.so',
            'devel/lib/super_lio_loop/super_lio_graph_backend_node',
            'devel/lib/livox_ros_driver2/livox_ros_driver2_node',
            'devel/lib/move_base/move_base', 'devel/lib/super_lio/super_lio_node',
            'devel/lib/super_lio/relocation_node',
            'devel/lib/cloud_to_occupancy_grid/cloud_to_occupancy_grid_node',
            'devel/lib/grinder_scheduler/scheduler_node.py',
            'devel/lib/grinder_chassis_driver/chassis_driver_node.py')


def run(*args, **kw):
    subprocess.run(args, check=True, **kw)


def version(value):
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9._-]{0,63}', value) or value == 'original':
        raise ValueError('Invalid version')
    return value


def abi():
    return dict(arch=platform.machine(), python=sys.implementation.cache_tag,
                ros='noetic', os=platform_version())


def platform_version():
    for line in Path('/etc/os-release').read_text().splitlines():
        if line.startswith('VERSION_ID='):
            return shlex.split(line.partition('=')[2])[0]
    raise ValueError('Missing OS version')


def check(root):
    for filename in REQUIRED:
        path = root / WS / filename
        if not path.is_file() or not path.stat().st_size:
            raise ValueError('Missing: ' + filename)
    if not list((root / MST).glob('_mst27_cpp*.so')):
        raise ValueError('Missing MST27 native extension')


BUILD = r"""
set -eo pipefail
source /opt/ros/noetic/setup.bash
bash scripts/build_livox_ros1.sh
linker=()
if command -v ld.gold >/dev/null; then
  linker=(-DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=gold -DCMAKE_SHARED_LINKER_FLAGS=-fuse-ld=gold)
fi
catkin_make --only-pkg-with-deps grinder_chassis_driver grinder_scheduler \
  super_lio super_lio_loop cloud_to_occupancy_grid livox_ros_driver2 \
  move_base carrot_planner clear_costmap_recovery rotate_recovery map_server navfn \
  regulated_pure_pursuit_controller teb_local_planner_tutorials \
  --cmake-args "${linker[@]}" -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCATKIN_ENABLE_TESTING=OFF \
  -DSUPER_LIO_REQUIRE_INDUSTRIAL_BACKEND=ON -DROS_EDITION=ROS1 \
  "-DLIVOX_LIDAR_SDK_LIBRARY=$PWD/../temp/grinder_sim_livox/sdk/sdk_core/liblivox_lidar_sdk_static.a" \
  "-DCMAKE_CXX_FLAGS=-I$PWD/src/drivers/ws_livox/src/Livox_SDK2/include" \
  --make-args help
cmake --build build --parallel "$CATKIN_JOBS" --target \
  grinder_chassis_driver_generate_messages grinder_scheduler_generate_messages super_lio_expansion_record super_lio_expansion_candidate super_lio_expansion_replay \
  livox_ros_driver2_generate_messages livox_ros_driver2_node \
  super_lio_node relocation_node super_lio_loop_node super_lio_graph_backend_node \
  cloud_to_occupancy_grid_node regulated_pure_pursuit_controller carrot_planner \
  move_base_node map_server map_server-map_saver clear_costmap_recovery rotate_recovery navfn
grep -q '^CMAKE_BUILD_TYPE:STRING=Release$' build/CMakeCache.txt
source devel/setup.bash
test -x devel/lib/super_lio/super_lio_expansion_candidate
test -x devel/lib/super_lio/super_lio_expansion_record
test -x devel/lib/super_lio/super_lio_expansion_replay
cmake -S ../third_party/path_planner/mst27 -B ../temp/mst -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build ../temp/mst --parallel "$CATKIN_JOBS"
"""


def snapshot(dest, commit):
    paths = ['catkin_ws/src', 'catkin_ws/scripts', 'catkin_ws/start_grinder_super_lio_base.sh',
             'third_party/sl_linka/sdk/python', str(MST / 'mst27.py'),
             str(MST / 'cpp'), str(MST / 'CMakeLists.txt')]
    with tempfile.TemporaryFile() as stream:
        run('git', 'archive', commit, *paths, cwd=ROOT, stdout=stream)
        stream.seek(0)
        with tarfile.open(fileobj=stream) as archive:
            for item in archive:
                path = Path(item.name)
                if ('grinder_gazebo' in path.parts
                        or path.suffix in ('.pcd', '.bag', '.pem', '.key')
                        or path.name.endswith('.local.yaml')):
                    continue
                if item.isdir():
                    continue
                if not item.isfile() or path.is_absolute() or '..' in path.parts:
                    raise ValueError(item.name)
                target = dest / path
                target.parent.mkdir(parents=True, exist_ok=True)
                with archive.extractfile(item) as src, target.open('xb') as out:
                    shutil.copyfileobj(src, out)
                if path.suffix in ('.py', '.sh') or item.mode & 0o111:
                    target.chmod(0o755)


def pack(root, output, key):
    check(root)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        bundle = Path(tmp) / output.name
        with tarfile.open(bundle, 'w:gz', dereference=True) as archive:
            for folder in (WS / 'src', WS / 'devel', WS / 'scripts', Path('third_party')):
                for file in sorted((root / folder).rglob('*')):
                    if file.is_symlink() and (not file.is_file() or root not in file.resolve().parents):
                        raise ValueError('Unsupported link: ' + str(file))
                    if file.is_file() and '__pycache__' not in file.parts and file.suffix != '.pyc':
                        archive.add(file, str(file.relative_to(root)), recursive=False)
            for path in (MANIFEST, WS / REQUIRED[0]):
                archive.add(root / path, str(path))
        run('openssl', 'dgst', '-sha256', '-sign', key, '-out', str(bundle)+'.sig', bundle)
        bundle.replace(output)
        os.replace(str(bundle)+'.sig', str(output)+'.sig')


def bundle_backend(root):
    """Include non-distro shared dependencies under their dynamic loader names."""
    lib = root / WS / 'devel/lib'
    report = subprocess.check_output(
        ['bash', '-ec', 'source devel/setup.bash; ldd devel/lib/super_lio_loop/super_lio_graph_backend_node'],
        cwd=root / WS, text=True)
    if 'not found' in report:
        raise RuntimeError(report)
    for line in report.splitlines():
        match = re.match(r'\s*(lib(?:gtsam|metis-gtsam|fast_gicp|small_gicp|GeographicLib)[\w.-]*\.so[.\d]*) => (/\S+)', line)
        if match:
            name, source = match.groups()
            if not (lib / name).exists():
                shutil.copy2(source, lib / name)


def build(base, args):
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    dest = base / 'releases' / version(args.version)
    output = Path.cwd() / ('Grinder-{}-{}.tar.gz'.format(args.version, platform.machine()))
    if output.exists() or Path(str(output)+'.sig').exists():
        raise FileExistsError(output)
    dest.mkdir(parents=True)
    try:
        print('Building committed HEAD', commit, dest, flush=True)
        snapshot(dest, commit)
        if args.cache:
            shutil.copytree(args.cache, dest / 'temp/grinder_livox_sources')
        env = dict(PATH='/usr/local/bin:/usr/bin:/bin', HOME=os.environ['HOME'],
                   LANG='C.UTF-8', CATKIN_JOBS=str(args.jobs))
        run('bash', '-c', BUILD, cwd=dest / WS, env=env)
        bundle_backend(dest)
        (dest / MANIFEST).write_text(json.dumps(dict(abi=abi(), version=args.version,
            path=str(dest), commit=commit, profile='mid360s-release-v1'), indent=2))
        pack(dest, output, args.key)
        print(output)
    finally:
        shutil.rmtree(dest)


def unpack(bundle, releases, public, verify_only=False):
    with tempfile.TemporaryDirectory(dir=releases) as tmp:
        staging = Path(tmp)
        local = staging / 'signed.tar.gz'
        shutil.copyfile(bundle, local)
        run('openssl', 'dgst', '-sha256', '-verify', public,
            '-signature', str(bundle)+'.sig', local)
        with tarfile.open(local, 'r:gz') as archive:
            for item in archive:
                path = Path(item.name)
                if (not item.isfile() or path.is_absolute() or '..' in path.parts or
                        not (path == Path(MANIFEST) or path.parts[:1] in [('catkin_ws',), ('third_party',)])):
                    raise ValueError('Invalid entry ' + item.name)
                target = staging / path
                target.parent.mkdir(parents=True, exist_ok=True)
                with archive.extractfile(item) as src, target.open('xb') as out:
                    shutil.copyfileobj(src, out)
                target.chmod(0o755 if item.mode & 0o111 else 0o644)
        local.unlink()
        info = json.loads((staging / MANIFEST).read_text())
        dest = releases / version(info['version'])
        if (info['abi'] != abi() or info['path'] != str(dest)
                or info['profile'] != 'mid360s-release-v1'):
            raise ValueError('Incompatible ABI, profile or build path')
        check(staging)
        if verify_only:
            print(json.dumps(info, indent=2))
            return (staging / SERVICE).read_bytes() if (staging / SERVICE).is_file() else None
        if os.path.lexists(dest):
            raise FileExistsError(dest)
        staging.rename(dest)
        return dest


def exchange(a, b):
    # Linux renameat2(RENAME_EXCHANGE) also swaps a real directory and a symlink.
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.renameat2(-100, os.fsencode(a), -100, os.fsencode(b), 2):
        raise OSError(ctypes.get_errno(), 'Cannot exchange release paths')


def preserve(old, dest, original, setup=''):
    # The packaged driver takes precedence over the board's external workspace.
    if (dest / LIVOX).is_dir():
        source = old / LIVOX
        if not source.is_dir() and setup:
            source = Path(subprocess.check_output(
                ['bash', '-c', 'source "$1" >/dev/null && rospack find livox_ros_driver2',
                 '_', setup], text=True).strip())
        for name in ('config/MID360s_config.json', 'launch_ROS1/msg_MID360s.launch'):
            shutil.copy2(source / name, dest / LIVOX / name)
    for name in DATA:
        (old / name).mkdir(parents=True, exist_ok=True)
        (dest / name).symlink_to(original / name, target_is_directory=True)
    src = WS / 'src'
    for target in (dest / src).rglob('*'):
        if target.suffix not in ('.yaml', '.yml', '.json', '.launch', '.config'):
            continue
        existing = old / target.relative_to(dest)
        if existing.is_file():
            shutil.copy2(existing, target)
    local = src / 'grinder_scheduler/config/scheduler.local.yaml'
    if (old / local).is_file():
        (dest / local).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(old / local, dest / local)


def inactive():
    state = subprocess.check_output(['systemctl', 'show', 'grinder.service',
                                     '-p', 'ActiveState', '--value'], text=True).strip()
    if state != 'inactive':
        raise RuntimeError('Stop tasks and grinder.service first: ' + state)


def preflight(target):
    # No ROS master or hardware access. Resolve dependencies at the final path.
    run('bash', '-ec', r"""
        source /opt/ros/noetic/setup.bash
        source devel/setup.bash
        source scripts/scheduler_config.sh
        configure_scheduler_config "$PWD" device
        cfg=src/2-dnavigation-package/2dnavigation/teb_local_planner_tutorials/cfg/diff_drive
        if grep -Eq '^[^#]*spatio_temporal_voxel_layer/' "$cfg/local_costmap_params.yaml"; then
            rospack find spatio_temporal_voxel_layer >/dev/null
        fi
        for binary in "$@"; do
            report=$(ldd "$binary")
            if grep -q 'not found' <<< "$report"; then
                echo "$binary: $report" >&2
                exit 1
            fi
        done
        # Older signed releases have no native expansion worker.
        if [[ -f src/grinder_scheduler/src/grinder_scheduler/expansion_worker.py ]]; then
            for worker in devel/lib/super_lio/super_lio_expansion_{record,candidate,replay}; do
                test -x "$worker" || exit 1
                report=$(ldd "$worker") || exit 1
                if grep -q 'not found' <<< "$report"; then exit 1; fi
            done
        elif [[ -f src/localization/Super-LIO/src/super_lio/src/super_lio_expansion/candidate.py ]]; then
            GRINDER_EXPANSION_BACKEND=cpp /usr/bin/python3 -c 'from super_lio_expansion import candidate, expansion_acceptance, expansion_space; from super_lio_expansion.expansion_backend import native; assert native.API == 1'
        elif [[ -f src/grinder_scheduler/src/grinder_scheduler/expansion_backend.py ]]; then
            GRINDER_EXPANSION_BACKEND=cpp /usr/bin/python3 -c 'from grinder_scheduler.expansion_backend import native; assert native.API == 1'
        fi
        cd ../third_party/path_planner/mst27
        /usr/bin/python3 -c 'import _mst27_cpp, numpy, scipy, cv2, grinder_scheduler, grinder_chassis_driver
from google.protobuf.internal import builder
import serial, paho.mqtt.client, matplotlib'
        """, '_', *(x for x in REQUIRED if x.startswith('devel/lib/') and not x.endswith('.py')),
        cwd=target / WS, timeout=45,
        env=dict(PATH='/usr/local/bin:/usr/bin:/bin', HOME=os.environ['HOME'], LANG='C.UTF-8'))


def start_checked():
    run('sudo', '-n', 'systemctl', 'start', 'grinder.service', timeout=45)
    deadline = time.monotonic() + 90
    stable = 0
    while time.monotonic() < deadline:
        run('systemctl', 'is-active', '--quiet', 'grinder.service')
        try:
            run('bash', '-c', 'source /opt/ros/noetic/setup.bash && '
                'for node in /grinder_scheduler /chassis_driver /move_base /super_lio_mode_manager; do '
                'rosnode ping -c 1 "$node" || exit 1; done',
                timeout=8, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            stable += 1
            if stable >= 3:
                return
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
            stable = 0
        time.sleep(2)
    raise RuntimeError('ROS startup health check failed')


def device_settings(host, lidar, port, baud, indicator):
    host, lidar = ipaddress.IPv4Address(host), ipaddress.IPv4Address(lidar)
    if host == lidar or any(ip.is_multicast or ip.is_unspecified or ip.is_loopback for ip in (host, lidar)):
        raise ValueError('Provide distinct host and MID-360S unicast IPv4 addresses')
    if not re.fullmatch(r'/dev/(tty[A-Za-z0-9]+|serial/by-id/[\w.:-]+)', port):
        raise ValueError('Invalid chassis serial port')
    if baud not in (9600, 19200, 38400, 57600, 115200) or not re.fullmatch(r'[\w:.-]*', indicator):
        raise ValueError('Invalid baud rate or indicator serial')
    return dict(host=str(host), lidar=str(lidar), port=port, baud=baud, indicator=indicator)


def seed(target, shared, device):
    """Prepare a first release without inventing a previous application version."""
    device = device_settings(**device)
    conf = target / LIVOX / 'config/MID360s_config.json'
    obj = json.loads(conf.read_text())
    obj['Mid360s']['host_net_info'][0]['host_ip'] = device['host']
    obj['lidar_configs'][0]['ip'] = device['lidar']
    conf.write_text(json.dumps(obj, indent=2) + '\n')
    text = (target / CHASSIS).read_text()
    for key, value in [('port', device['port']), ('baudrate', device['baud'])]:
        text, count = re.subn('^' + key + ':.*$', key + ': ' + str(value), text, flags=re.M)
        if count != 1:
            raise ValueError('Missing or duplicate chassis parameter: ' + key)
    (target / CHASSIS).write_text(text)
    launch = (target / NAV).read_text()
    if 'name="LD_PRELOAD"' not in launch:
        launch, count = re.subn(r'(<node\s+pkg="move_base"[^>]*>)',
                                r'\1' + '\n    <env name="LD_PRELOAD" value="libjemalloc.so.2" />', launch)
        if count != 1:
            raise ValueError('Expected one move_base node')
        (target / NAV).write_text(launch)
    for name in DATA:
        (shared / name).mkdir(parents=True, exist_ok=True)
        (target / name).symlink_to(shared / name, target_is_directory=True)
    # ROS map_server defaults: grey 127 lies between free and occupied.
    nav = shared / 'maps/grinder_map.yaml'
    if not nav.exists():
        image = nav.with_name('unmapped.pgm')
        if not image.exists():
            image.write_bytes(b'P5\n20 20\n255\n' + bytes([127]) * 400)
        nav.write_text('image: unmapped.pgm\nresolution: 0.05\norigin: [-0.5, -0.5, 0]\n'
                       'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def first_install(base, bundle, public, device):
    live = base / 'Grinder'
    if not bundle or device is None:
        raise ValueError('No current release. Run init for a new board.')
    inactive()
    target = unpack(bundle, base / 'releases', public)
    try:
        seed(target, base / 'releases/original', device)
        preflight(target)
        inactive()
        live.symlink_to(target)
    except BaseException:
        shutil.rmtree(target)
        raise
    try:
        start_checked()
    except BaseException:
        run('sudo', '-n', 'systemctl', 'stop', 'grinder.service', timeout=45)
        inactive()
        if live.is_symlink() and live.resolve() == target:
            live.unlink()
            shutil.rmtree(target)
        raise
    print('First installation active:', target)


def activate(base, bundle=None, public=PUBLIC, setup='', device=None):
    live = base / 'Grinder'
    releases = base / 'releases'
    original = releases / 'original'
    if not os.path.lexists(live):
        return first_install(base, bundle, public, device)
    old = live.resolve(strict=True)
    first = not live.is_symlink()
    if first and os.path.lexists(original):
        raise ValueError('Original backup path occupied')
    if not first and old.parent != releases:
        raise ValueError('Unmanaged Grinder link')
    if not (old / WS / 'devel/setup.bash').is_file():
        raise ValueError('Existing Noetic deployment required')
    inactive()
    if bundle:
        target = unpack(bundle, releases, public)
        try:
            preserve(old, target, original, setup)
            preflight(target)
            (target / '.previous').write_text('original' if first else old.name)
        except BaseException:
            shutil.rmtree(target)
            raise
    else:
        if first or old == original or not (old / '.previous').is_file():
            raise ValueError('No earlier release')
        prev = (old / '.previous').read_text()
        target = releases / ('original' if prev == 'original' else version(prev))
        if target.is_symlink() or not (target / WS / 'devel/setup.bash').is_file():
            raise ValueError('Invalid previous release')
    inactive()
    with tempfile.TemporaryDirectory(dir=releases) as tmp:
        swap = original if first else Path(tmp) / 'swap'
        swap.symlink_to(target)
        try:
            exchange(live, swap)
        except BaseException:
            if first and swap.is_symlink():
                swap.unlink()
            raise
        try:
            start_checked()
        except BaseException:
            run('sudo', '-n', 'systemctl', 'stop', 'grinder.service', timeout=45)
            inactive()
            exchange(live, swap)
            if first:
                original.unlink()
            print('Restored previous release, service stopped:', old, file=sys.stderr)
            raise
    print('Active:', target)


RUNTIME = """
ros-noetic-ros-base ros-noetic-navigation ros-noetic-pcl-ros ros-noetic-cv-bridge
ros-noetic-tf2-geometry-msgs ros-noetic-laser-geometry ros-noetic-robot-state-publisher
ros-noetic-xacro ros-noetic-tf-conversions ros-noetic-eigen-conversions
ros-noetic-tf2-sensor-msgs ros-noetic-mbf-costmap-core ros-noetic-mbf-msgs
ros-noetic-spatio-temporal-voxel-layer libjemalloc2 libmetis5 libgoogle-glog0v5
libgflags2.2 libyaml-cpp0.6 libceres1 libusb-1.0-0 libtbb2 libgomp1
python3-yaml python3-serial python3-paho-mqtt python3-numpy python3-scipy
python3-matplotlib python3-opencv python3-pip python3-pil ffmpeg iproute2
""".split()


def provision():
    apt = ['sudo', 'env', 'DEBIAN_FRONTEND=noninteractive', 'apt-get']
    install = apt + ['install', '--no-install-recommends', '-y']
    run(*apt, 'update')
    run(*install, 'curl', 'ca-certificates', 'openssl', 'gnupg')
    if subprocess.call(['apt-cache', 'show', 'ros-noetic-ros-base'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL):
        with tempfile.TemporaryDirectory() as tmp:
            key = Path(tmp) / 'ros.gpg'
            run('curl', '-fsSL', 'https://raw.githubusercontent.com/ros/rosdistro/master/ros.key',
                '-o', key)
            run('gpg', '--show-keys', key)
            run('sudo', 'install', '-m', '0644', key, '/usr/share/keyrings/grinder-ros.gpg')
            source = Path(tmp) / 'grinder-ros.list'
            source.write_text('deb [signed-by=/usr/share/keyrings/grinder-ros.gpg] '
                              'http://packages.ros.org/ros/ubuntu focal main\n')
            run('sudo', 'install', '-m', '0644', source, '/etc/apt/sources.list.d/grinder-ros.list')
        run(*apt, 'update')
    run(*install, *RUNTIME)
    run('sudo', '/usr/bin/python3', '-m', 'pip', 'install', '--only-binary=:all:', 'protobuf==4.25.1')


def initialize(base, args, user):
    if platform_version() != '20.04' or sys.version_info[:2] != (3, 8):
        raise ValueError('Use Ubuntu 20.04 with /usr/bin/python3 (3.8)')
    device = device_settings(args.host_ip, args.lidar_ip, args.port, args.baud, args.indicator)
    if os.path.lexists(base / 'Grinder'):
        raise ValueError('Existing deployment. Use install instead.')
    key = args.public_key.read_bytes()
    if PUBLIC.exists() and PUBLIC.read_bytes() != key:
        raise ValueError('Refusing to replace the trusted release key')
    if CONFIG.exists() and not DEVICE.exists():
        raise ValueError('Existing startup.conf belongs to another deployment')
    if DEVICE.exists() and json.loads(DEVICE.read_text()) != device:
        raise ValueError('Previous initialization used different device settings')
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        pub = tmp / 'release.pub'
        pub.write_bytes(key)
        service = unpack(args.bundle, base / 'releases', pub, verify_only=True)
        if not service:
            raise ValueError('Signed release lacks grinder-service')
        if not args.preinstalled:
            provision()
        run('sudo', '-v')
        run('sudo', 'install', '-d', '-m', '0755', '/etc/grinder')
        settings = tmp / 'device.json'
        settings.write_text(json.dumps(device))
        workspace = base / 'Grinder' / WS
        values = dict(AUTOSTART='0', RUN_USER=user, WORKSPACE=str(workspace),
                      NAV_MAP_YAML=str(workspace.parent / 'maps/grinder_map.yaml'),
                      LIVOX_SETUP='', START_INDICATOR='1' if args.indicator else '0',
                      INDICATOR_USB_SERIAL_NUMBER=args.indicator, INDICATOR_DEVICE='',
                      GRINDER_DISC_LIFT_SUPPORTED='')
        startup = tmp / 'startup.conf'
        startup.write_text(''.join(k + '=' + shlex.quote(v) + '\n' for k, v in values.items()))
        for src, dest in ((pub, PUBLIC), (settings, DEVICE), (startup, CONFIG)):
            if not dest.exists():
                run('sudo', 'install', '-m', '0644', src, dest)
        manager = tmp / 'grinder-service'
        manager.write_bytes(service)
        run('sudo', '/usr/bin/python3', '-I', manager, 'install', '--workspace', workspace, '--user', user)
        command = Path('/usr/local/bin/grinder-release')
        if Path(__file__).resolve() != command:
            tool = tmp / 'grinder-release'
            tool.write_text(Path(__file__).read_text())
            run('sudo', 'install', '-m', '0755', tool, command)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base', type=Path, default=Path('/home/ztl/work'))
    commands = parser.add_subparsers(dest='action', required=True)
    build_cmd = commands.add_parser('build')
    build_cmd.add_argument('version', type=version)
    build_cmd.add_argument('--key', type=Path, required=True)
    build_cmd.add_argument('--cache', type=Path)
    build_cmd.add_argument('--jobs', type=int, default=2)
    commands.add_parser('status')
    init = commands.add_parser('init', help='Initialize a blank board and install the signed release')
    init.add_argument('bundle', type=Path)
    init.add_argument('--public-key', type=Path, required=True)
    init.add_argument('--host-ip', required=True)
    init.add_argument('--lidar-ip', required=True)
    init.add_argument('--port', default='/dev/ttyS3')
    init.add_argument('--baud', type=int, required=True)
    init.add_argument('--indicator', default='', help='ESP32 USB serial number')
    init.add_argument('--preinstalled', action='store_true', help='Skip APT and pip on provisioned images')
    init.add_argument('--isolated', action='store_true', required=True)
    commands.add_parser('verify').add_argument('bundle', type=Path)
    for name in ('install', 'rollback'):
        cmd = commands.add_parser(name)
        cmd.add_argument('--isolated', action='store_true', required=True,
                         help='Operator confirmed drives and disc physically isolated')
        if name == 'install':
            cmd.add_argument('bundle', type=Path)
    args = parser.parse_args()
    base = args.base.resolve()
    if args.action in ('init', 'install', 'rollback') and not os.getuid():
        parser.error('Run as the non-root service user with sudo privileges')
    if args.action == 'status':
        if not os.path.lexists(base / 'Grinder'):
            print('No current release')
            return
        current = (base / 'Grinder').resolve(strict=True)
        print(current)
        if (current / MANIFEST).is_file():
            print((current / MANIFEST).read_text())
        if (current / '.previous').is_file():
            print('Previous:', (current / '.previous').read_text())
        return
    releases = base / 'releases'
    releases.mkdir(parents=True, exist_ok=True)
    with (releases / '.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.action == 'build':
            if args.jobs < 1:
                parser.error('jobs must be positive')
            build(base, args)
        elif args.action == 'verify':
            unpack(args.bundle, releases, PUBLIC, verify_only=True)
        else:
            import pwd
            user = pwd.getpwuid(os.getuid()).pw_name
            if args.action == 'init':
                initialize(base, args, user)
            config = {}
            for line in CONFIG.read_text().splitlines():
                key, sep, value = line.partition('=')
                if sep and key.strip() in ('WORKSPACE', 'RUN_USER', 'LIVOX_SETUP'):
                    config[key.strip()] = (shlex.split(value, comments=True) or [''])[0]
            if config['RUN_USER'] != user or Path(config['WORKSPACE']) != base / 'Grinder' / WS:
                raise ValueError('Run as configured account with matching --base')
            run('sudo', '-v')
            fresh = not os.path.lexists(base / 'Grinder')
            device = json.loads(DEVICE.read_text()) if fresh and DEVICE.exists() else None
            activate(base, getattr(args, 'bundle', None), setup=config.get('LIVOX_SETUP', ''), device=device)
            if fresh:
                run('sudo', '/usr/local/bin/grinder-service', 'enable')


if __name__ == '__main__':
    main()
