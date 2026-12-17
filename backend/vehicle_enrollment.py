"""Physical vehicle configuration and SSH provisioning."""
import base64
import hashlib
import ipaddress
import json
import os
import re
import shlex
import socket
import subprocess
import tempfile
import threading
import time
from pathlib import Path
from urllib.parse import urlsplit
from urllib.request import build_opener, ProxyHandler

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import FileResponse
from starlette.concurrency import run_in_threadpool

from scripts.vehicle_registry import BUILT_IN_CARS, CAR_ID, REGISTRY_PATH, car_order, default_pose, next_car_id, read_configuration

from .config import ROOT, RUNTIME
from .fleet import HOSTS, RESOURCE_PORT

ROS_BRIDGE = 'http://127.0.0.1:8790'
MOCAP_HOST = ipaddress.IPv4Address(os.environ.get('CARLADT_VRPN_HOST', '192.168.31.31'))
MOCAP_PORT = int(os.environ.get('CARLADT_VRPN_PORT', '3883'))
ROS_DOMAIN = int(os.environ.get('CARLADT_FLEET_ROS_DOMAIN', '0'))
USERNAME = re.compile(r'[A-Za-z_][A-Za-z0-9_-]{0,31}\Z')
NETWORK = ipaddress.IPv4Network(os.environ.get('CARLADT_ENROLL_NETWORK', '192.168.31.0/24'))
DIRECT_HTTP = build_opener(ProxyHandler({}))
CAMERA_RUNTIME = ROOT / 'vehicle_agent/camera/rdk-x5-python310.tar.gz'


def camera_runtime_digest():
    try:
        with CAMERA_RUNTIME.open('rb') as archive:
            return hashlib.file_digest(archive, 'sha256').hexdigest()
    except FileNotFoundError:
        return ''


def get_json(url, timeout=2):
    with DIRECT_HTTP.open(url, timeout=timeout) as response:
        return json.loads(response.read(65537))


def active_vehicles(config):
    defaults = {car: dict(label=car, ip=HOSTS.get(car), username='sunrise',
                          pose_topic=default_pose(car), mocap_setup='existing')
                for car in BUILT_IN_CARS}
    return {
        car: {**defaults.get(car, {}), **row}
        for car, row in {**{car: {} for car in defaults}, **config['vehicles']}.items()
        if car not in config['hidden']
    }


def topic_options(vehicles):
    assigned = {v['pose_topic']: car for car, v in vehicles.items() if v.get('pose_topic')}
    try:
        return sorted(get_json(ROS_BRIDGE + '/topics').get('mocap_pose_topics') or []), assigned, True
    except (OSError, ValueError, AttributeError):
        return [], assigned, False


def checked_vehicle(body, config, car=None):
    active = active_vehicles(config)
    old = active.get(car, {})
    name = body.get('name', '').strip() if isinstance(body.get('name'), str) else ''
    ip = body.get('ip', '').strip() if isinstance(body.get('ip'), str) else ''
    username = body.get('username', '').strip() if isinstance(body.get('username'), str) else ''
    password = body.get('password', '')
    topic = body.get('pose_topic') or None
    if not 1 <= len(name) <= 24 or any(ord(char) < 32 for char in name):
        raise HTTPException(422, '请输入 1 到 24 个字符的车辆名称')
    if not USERNAME.fullmatch(username):
        raise HTTPException(422, '请输入有效的 SSH 用户名')
    if not isinstance(password, str) or len(password) > 256 or any(char in password for char in ('\r','\n','\0')):
        raise HTTPException(422, 'SSH 密码格式无效')
    try:
        address = ipaddress.IPv4Address(ip)
    except ValueError as exc:
        raise HTTPException(422, '请输入车端 IPv4 地址') from exc
    if address not in NETWORK or address in (NETWORK.network_address, NETWORK.broadcast_address, MOCAP_HOST):
        raise HTTPException(422, f'请填写车队网段 {NETWORK} 内的车辆 IP')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as connection:
        connection.connect((ip, 22))
        if connection.getsockname()[0] == ip:
            raise HTTPException(422, '车端 IP 不能与控制台服务器相同')
    if car is None:
        car = name if CAR_ID.fullmatch(name) else next_car_id(config)
        if car in active or car in config['hidden']:
            raise HTTPException(409, '该车辆编号已使用，请填写新的名称')
    if not CAR_ID.fullmatch(car):
        raise HTTPException(409, '车队编号已用完')
    for other, row in active.items():
        if other != car and (row.get('ip') == ip or name.casefold() in {other.casefold(), row['label'].casefold()}):
            raise HTTPException(409, '该车端 IP 或车辆名称已使用')
    if topic is not None and topic != old.get('pose_topic'):
        topics, assigned, _ = topic_options(active)
        if topic not in topics or assigned.get(topic) not in (None, car):
            raise HTTPException(409, '该动捕话题已被使用或已停止发布')
    if not password and (not old or ip != old.get('ip') or username != old.get('username')):
        raise HTTPException(422, '新接入或更换 IP、用户名时需要 SSH 密码')
    setup = {key: old.get(key, 'pending') if ip == old.get('ip') else 'pending'
             for key in ('mocap_setup', 'chassis_setup', 'camera_setup')}
    return car, dict(label=name, ip=ip, username=username, pose_topic=topic, **setup), password


def resource_unit(car, ip, username, collector):
    return f"""[Unit]
Description=CARLA DT resource telemetry for {car}
Wants=network-online.target
After=network-online.target

[Service]
User={username}
ExecStart=/usr/bin/python3 -B /usr/local/libexec/carladt/vehicle_resource_monitor.py --car {car} --host {ip} --collector {collector} --port {RESOURCE_PORT} --interval 2 --gpu-load-path /run/carladt-gpu-load
Restart=on-failure
RestartSec=3
NoNewPrivileges=true
ProtectSystem=strict
ProtectHome=true
PrivateTmp=true
BindReadOnlyPaths=-/sys/kernel/debug/gc/load:/run/carladt-gpu-load
RestrictAddressFamilies=AF_INET AF_UNIX

[Install]
WantedBy=multi-user.target
"""


def mocap_unit(car, username):
    return f"""[Unit]
Description=CARLA DT VRPN receiver for {car}
Wants=network-online.target
After=network-online.target

[Service]
User={username}
Environment=ROS_DOMAIN_ID={ROS_DOMAIN}
Environment=ROS_LOCALHOST_ONLY=0
ExecStart=/bin/bash /usr/local/libexec/carladt/vehicle_mocap.sh
Restart=on-failure
RestartSec=5
NoNewPrivileges=true

[Install]
WantedBy=multi-user.target
"""


def mocap_launcher(car):
    return f"""#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
for overlay in "$HOME/ros2_ws/install" "$HOME/ros2_ws/install-rcar1-backstepping" "$HOME/yahboomcar_ros2_ws/yahboomcar_ws/install"; do
    if test -f "$overlay/local_setup.bash"; then source "$overlay/local_setup.bash"; fi
done
export ROS_DOMAIN_ID={ROS_DOMAIN}
export ROS_LOCALHOST_ONLY=0
exec /opt/ros/humble/bin/ros2 run vrpn_mocap client_node --ros-args \\
    -r __ns:=/vrpn_mocap/enrolled_{car} -r __node:=carladt_{car}_vrpn \\
    -p server:={MOCAP_HOST} -p port:={MOCAP_PORT} -p update_freq:=30.0
"""


def stack_unit(description, username, command, nice=0):
    return f"""[Unit]
Description={description}

[Service]
Type=simple
User={username}
ExecStart={command}
Restart=on-failure
RestartSec=3
Nice={nice}
NoNewPrivileges=true

[Install]
WantedBy=multi-user.target
"""


def install_agent(car, registration, password):
    ip, username = registration['ip'], registration['username']
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as connection:
        connection.connect((ip, 22))
        collector = connection.getsockname()[0]

    def encoded(content):
        return base64.b64encode(content).decode('ascii')

    files = {
        'agent.py': encoded((ROOT / 'vehicle_agent/vehicle_resource_monitor.py').read_bytes()),
        'resource.service': encoded(resource_unit(car, ip, username, collector).encode()),
        'mocap.service': encoded(mocap_unit(car, username).encode()),
        'mocap.sh': encoded(mocap_launcher(car).encode()),
    }
    agent = ROOT / 'vehicle_agent'
    for name in ('camera_webrtc.py', 'capture_nv12.py', 'rdk_h264'):
        files[name] = encoded((agent / 'camera' / name).read_bytes())
    files.update({
        'stack.sh': encoded((agent / 'install_vehicle_stack.sh').read_bytes()),
        'chassis.sh': encoded((agent / 'vehicle_chassis.sh').read_bytes()),
        'chassis.service': encoded(stack_unit(
            f'CARLA DT chassis driver for {car}', username,
            f'/usr/local/libexec/carladt/vehicle_chassis.sh {car} {ROS_DOMAIN}').encode()),
        'camera.service': encoded(stack_unit(
            f'CARLA DT WebRTC camera for {car}', username,
            '/usr/local/libexec/carladt/camera/venv/bin/python '
            f'/usr/local/libexec/carladt/camera/camera_webrtc.py --server {collector}', nice=8).encode()),
    })
    write_files = '\n'.join(f"printf '%s' '{content}' | base64 -d > \"$temp/{name}\"" for name, content in files.items())
    cleanup = ' '.join(f'"$temp/{name}"' for name in files)
    runtime_digest = camera_runtime_digest()
    runtime_url = f'http://{collector}:8765/api/fleet/camera-runtime/{runtime_digest}' if runtime_digest else ''
    script = f"""set -eu
echo CARLADT_INSTALL_STARTED
test -x /usr/bin/python3
resource_unit=carladt-vehicle-resources.service
mocap_unit=carladt-vehicle-mocap.service
resource=/etc/systemd/system/$resource_unit
mocap=/etc/systemd/system/$mocap_unit
if test -e "$resource" && ! grep -Fq -- '--car {car} ' "$resource"; then
    echo CARLADT_SERVICE_CONFLICT >&2
    exit 19
fi
temp=$(mktemp -d)
trap 'rm -f -- {cleanup} "$temp/camera-runtime.tar.gz"; rmdir -- "$temp"' EXIT
{write_files}
install -D -o root -g root -m 0644 "$temp/agent.py" /usr/local/libexec/carladt/vehicle_resource_monitor.py
install -o root -g root -m 0644 "$temp/resource.service" "$resource"
systemctl daemon-reload
systemctl enable "$resource_unit"
systemctl restart "$resource_unit"
/bin/sh "$temp/stack.sh" "$temp" {username} {shlex.quote(runtime_url)} {shlex.quote(runtime_digest)}
if ! test -x /opt/ros/humble/bin/ros2; then
    echo CARLADT_MOCAP_NEEDS_ROS
    exit 0
fi
if ! sudo -u {username} -H /bin/bash -c '. /opt/ros/humble/setup.bash; for d in "$HOME/ros2_ws/install" "$HOME/ros2_ws/install-rcar1-backstepping" "$HOME/yahboomcar_ros2_ws/yahboomcar_ws/install"; do [ ! -f "$d/local_setup.bash" ] || . "$d/local_setup.bash"; done; ros2 pkg executables vrpn_mocap | grep -qx "vrpn_mocap client_node"'; then
    if ! DEBIAN_FRONTEND=noninteractive timeout 65 apt-get install -y --no-install-recommends ros-humble-vrpn-mocap; then
        echo CARLADT_MOCAP_NEEDS_PACKAGE
        exit 0
    fi
fi
install -o root -g root -m 0644 "$temp/mocap.sh" /usr/local/libexec/carladt/vehicle_mocap.sh
install -o root -g root -m 0644 "$temp/mocap.service" "$mocap"
systemctl daemon-reload
if systemctl enable "$mocap_unit" && systemctl restart "$mocap_unit" && sleep 1 && systemctl is-active --quiet "$mocap_unit"; then
    echo CARLADT_MOCAP_READY
else
    echo CARLADT_MOCAP_FAILED
fi
"""
    remote = shlex.quote(script)
    command = f'echo CARLADT_SSH_CONNECTED; if test "$(id -u)" = 0; then exec /bin/sh -c {remote}; else exec sudo -S -p "" /bin/sh -c {remote}; fi'
    known_hosts = RUNTIME / 'vehicle_enrollment_known_hosts'
    read_fd, write_fd = os.pipe()
    try:
        try:
            secret = (password + '\n').encode()
            os.write(write_fd, secret)
        finally:
            os.close(write_fd)
        result = subprocess.run([
            'sshpass', '-d', str(read_fd), 'ssh', '-F', '/dev/null', '-T',
            '-o', 'ConnectTimeout=6', '-o', 'NumberOfPasswordPrompts=1',
            '-o', 'PreferredAuthentications=password,keyboard-interactive',
            '-o', 'StrictHostKeyChecking=accept-new',
            '-o', f'UserKnownHostsFile={known_hosts}',
            '-l', username, ip, command,
        ], input=secret, pass_fds=(read_fd,), capture_output=True, timeout=435)
    except subprocess.TimeoutExpired as exc:
        raise HTTPException(504, '连接或部署超时，请确认车端在线后重试') from exc
    finally:
        os.close(read_fd)
    if result.returncode:
        error = result.stderr
        logged_in = b"CARLADT_SSH_CONNECTED" in result.stdout.splitlines()
        installing = b"CARLADT_INSTALL_STARTED" in result.stdout.splitlines()
        if not logged_in:
            if result.returncode in (6, 7) or b"HOST IDENTIFICATION HAS CHANGED" in error:
                raise HTTPException(409, "SSH 主机密钥与上次接入不符")
            if result.returncode == 5 or (b"Permission denied (" in error and result.returncode == 255):
                raise HTTPException(401, "SSH 密码认证失败，请核对车端用户名和密码")
            raise HTTPException(502, "SSH 连接未建立，请检查车端地址、22 端口和 SSH 服务")
        if not installing:
            raise HTTPException(502, "SSH 登录成功，但车端未授予安装服务所需的 sudo 权限")
        if b"CARLADT_SERVICE_CONFLICT" in error:
            raise HTTPException(409, "车端资源服务已被另一个车辆编号占用")
        raise HTTPException(502, "SSH 登录成功，但车端采集服务安装或启动失败，请查看车端 systemd 日志")
    for _ in range(9):
        try:
            data = get_json(f'http://{ip}:{RESOURCE_PORT}/resources', timeout=.7)
            if data.get('car') == car and data.get('source') == 'vehicle' and data.get('cpu') is not None:
                break
        except (OSError, ValueError, AttributeError):
            pass
        time.sleep(.4)
    else:
        raise HTTPException(502, '车端采集服务已安装，但服务器暂未收到数据，可填写密码重试')
    markers = set(result.stdout.decode(errors='replace').splitlines())
    setup = {}
    for component, statuses in {
        'mocap': {'READY': 'waiting_pose', 'NEEDS_ROS': 'needs_ros', 'NEEDS_PACKAGE': 'needs_package'},
        'chassis': {'READY': 'ready', 'ENABLED': 'enabled'},
        'camera': {'READY': 'ready', 'EXISTING': 'existing'},
    }.items():
        setup[component + '_setup'] = next((state for marker, state in statuses.items()
            if f'CARLADT_{component.upper()}_{marker}' in markers), 'failed')
    return setup


def available_default_topic(car, vehicles):
    expected = f'/vrpn_mocap/enrolled_{car}/{car}/pose'
    for _ in range(4):
        topics, assigned, _ = topic_options(vehicles)
        if expected in topics and assigned.get(expected) in (None, car):
            return expected
        time.sleep(1)
    return None


def save_configuration(config):
    with tempfile.NamedTemporaryFile(dir=REGISTRY_PATH.parent, mode='w', encoding='utf-8', delete=False) as stream:
        try:
            json.dump(config, stream, ensure_ascii=False, indent=2)
            stream.write('\n')
            stream.flush()
            os.fsync(stream.fileno())
            os.replace(stream.name, REGISTRY_PATH)
        finally:
            Path(stream.name).unlink(missing_ok=True)


async def read_body(request):
    origin = request.headers.get('origin')
    if origin and urlsplit(origin).netloc != request.headers.get('host'):
        raise HTTPException(403, '请从控制台页面完成车辆编辑')
    data = await request.body()
    if len(data) > 8192:
        raise HTTPException(413, '车辆信息过长')
    try:
        body = json.loads(data)
    except ValueError as exc:
        raise HTTPException(422, '车辆信息格式无效') from exc
    if not isinstance(body, dict):
        raise HTTPException(422, '车辆信息格式无效')
    return body


def sync_vehicle_trackers(session, active):
    for car, tracker in session.trackers.items():
        ip = active.get(car, {}).get('ip')
        tracker.available = bool(ip)
        if ip and ip != HOSTS.get(car):
            tracker.url = f'http://{ip}:8791'
        else:
            tracker.url = tracker.default_url


def enrollment_router(session):
    router = APIRouter(prefix='/api/fleet')
    lock = threading.Lock()
    sync_vehicle_trackers(session, active_vehicles(read_configuration()))

    @router.get('/camera-runtime/{digest}')
    def camera_runtime(digest: str, request: Request):
        peer = request.client.host if request.client else ''
        if not peer or ipaddress.ip_address(peer) not in NETWORK or digest != camera_runtime_digest():
            raise HTTPException(404, '车端相机运行包不可用')
        return FileResponse(CAMERA_RUNTIME, media_type='application/gzip')

    @router.get('/enrollment')
    def options():
        config = read_configuration()
        topics, assigned, bridge_ready = topic_options(active_vehicles(config))
        return dict(next_name=next_car_id(config), topics=topics, assigned=assigned, bridge_ready=bridge_ready)

    def require_idle():
        if session.config.mode not in ('physical', 'synchronized'):
            raise HTTPException(409, '请先选择只控制物理车或虚实同步控制')
        if session.tracking() or session.example.active or session.snapshot().get('status') in (
            'running', 'resetting', 'preparing', 'stopping', 'manual'
        ):
            raise HTTPException(409, '请先停止车辆任务')

    def modify(body, car=None, delete=False):
        if not lock.acquire(blocking=False):
            raise HTTPException(409, '另一项车辆设置正在保存，请稍后重试')
        try:
            require_idle()
            config = read_configuration()
            active = active_vehicles(config)
            if car and car not in active:
                raise HTTPException(404, '车辆已删除或不存在')
            if delete:
                if body.get('confirmed') is not True:
                    raise HTTPException(422, '请确认删除车辆')
                config['last_number'] = max(car_order(car), config['last_number'])
                config['vehicles'].pop(car, None)
                if car in BUILT_IN_CARS:
                    config['hidden'].append(car)
                order = config['scene_order'].get('physical', [])
                config['scene_order']['physical'] = [key for key in order if key != 'vehicle:' + car]
                result = {'id': car, 'deleted': True}
            else:
                creating = car is None
                car, registration, password = checked_vehicle(body, config, car)
                config["last_number"] = max(car_order(car), config["last_number"])
                if creating:
                    config["vehicles"][car] = dict(registration)
                    save_configuration(config)
                    session.fleet.apply_configuration(config)
                provision_error = None
                try:
                    if password:
                        registration.update(install_agent(car, registration, password))
                        if creating and not registration['pose_topic'] and registration['mocap_setup'] == 'waiting_pose':
                            registration['pose_topic'] = available_default_topic(car, active)
                except (HTTPException, OSError) as exc:
                    if not creating:
                        raise
                    registration["mocap_setup"] = "provision_failed"
                    provision_error = exc.detail if isinstance(exc, HTTPException) else "无法连接车端服务"
                if not creating:
                    require_idle()
                config["vehicles"][car] = registration
                result = {"id": car, **registration, "provision_error": provision_error}
            save_configuration(config)
            session.fleet.apply_configuration(config)
            sync_vehicle_trackers(session, active_vehicles(config))
            return result
        except OSError as exc:
            raise HTTPException(502, '车辆设置未保存，请检查车端连接和服务器磁盘') from exc
        finally:
            lock.release()

    @router.post('/enrollment')
    async def enroll(request: Request):
        return await run_in_threadpool(modify, await read_body(request))

    @router.post('/vehicles/{car}')
    async def edit(car: str, request: Request):
        return await run_in_threadpool(modify, await read_body(request), car)

    @router.post('/vehicles/{car}/delete')
    async def delete(car: str, request: Request):
        return await run_in_threadpool(modify, await read_body(request), car, True)

    @router.post('/scene-order')
    async def scene_order(request: Request):
        body = await read_body(request)
        group, order = body.get('group'), body.get('order')
        if (group not in ('virtual', 'physical') or not isinstance(order, list) or len(order) > 128
            or any(not isinstance(key, str) or not key.startswith(('actor:', 'vehicle:')) or len(key) > 72 for key in order)
            or len(set(order)) != len(order)):
            raise HTTPException(422, '场景对象排序格式无效')

        def persist():
            if not lock.acquire(blocking=False):
                raise HTTPException(409, '另一项车辆设置正在保存，请稍后重试')
            try:
                config = read_configuration()
                config['scene_order'][group] = order
                save_configuration(config)
                session.fleet.apply_configuration(config)
                return {'group': group, 'order': order}
            finally:
                lock.release()

        return await run_in_threadpool(persist)

    return router
