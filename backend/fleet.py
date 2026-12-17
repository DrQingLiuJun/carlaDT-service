"""三辆物理车的实时位姿与状态（动捕 VRPN + 电量）。

数据来自 fleet 桥（按顺序尝试，第一个可用的胜出）：
    {"vehicles": {"Rcar1": {"x": 1.23, "y": 0.45, "yaw": 0.12, "t": 1700000000.0,
                            "online": true, "battery": 97.5}, ...}}

- ``x``/``y``/``yaw`` 为动捕米制坐标与航向（弧度）；``t`` 为采集时刻（秒）。
- ``online`` 可选；缺省时以数据新鲜度判定。``battery`` 可选，0-100 百分比。
- 三辆车始终各占一行；没有动捕数据时位姿为 ``None``，由前端显示占位符。
"""
import json
import math
import os
import subprocess
import threading
import time
import urllib.request
from collections import deque

from scripts.vehicle_registry import BUILT_IN_CARS, car_order, default_pose, mocap_car_id, read_configuration

from .coords import PHYSICAL_VEHICLE_M, X_SCALE, Y_SCALE, mocap_to_map, rigid_to_center

URLS = [u.strip() for u in os.environ.get(
    'CARLADT_FLEET_URL',
    'http://127.0.0.1:8790/fleet,http://192.168.31.222:8790/fleet').split(',') if u.strip()]
NAMES = list(BUILT_IN_CARS)
LABELS = {'Rcar1': 'Rcar1', 'Rcar2': 'Rcar2', 'Rcar3': 'Rcar3'}
STALE_S = 2.0
# 键盘控制转发目标：本机 ROS 桥的 /cmd（由它发布到 /RcarN/cmd_vel）
CMD_URL = os.environ.get('CARLADT_FLEET_CMD', 'http://127.0.0.1:8790/cmd')


def _parse_hosts(raw):
    """解析 CARLADT_FLEET_HOSTS="Rcar1=ip,Rcar2=ip,Rcar3=ip"。"""
    hosts = {}
    for part in (raw or '').split(','):
        if '=' in part:
            key, value = part.split('=', 1)
            if key.strip():
                hosts[key.strip()] = value.strip()
    return hosts


# 物理车 IP：在线与否以 ping 通为准
HOSTS = _parse_hosts(os.environ.get(
    'CARLADT_FLEET_HOSTS',
    'Rcar1=192.168.31.222,Rcar2=192.168.31.223,Rcar3=192.168.31.206'))
PING_INTERVAL = float(os.environ.get('CARLADT_PING_INTERVAL', '1.0'))
PING_TIMEOUT = max(1, int(round(float(os.environ.get('CARLADT_PING_TIMEOUT', '1.0')))))
# 单次丢包不判离线：在宽限窗口内有任一次 ping 通则视为在线
PING_GRACE = float(os.environ.get('CARLADT_PING_GRACE', '3.0'))
RESOURCE_STALE_S = 6.0
RESOURCE_PORT = int(os.environ.get('CARLADT_RESOURCE_PORT', '8792'))

# Physical footprint in the equivalent map units used by the renderer.
CAR_LEN = PHYSICAL_VEHICLE_M[0] * X_SCALE
CAR_WID = PHYSICAL_VEHICLE_M[1] * Y_SCALE

# 桥可能使用的电量字段名（按优先级尝试，也接受嵌套字典）
BATTERY_KEYS = ('battery', 'battery_percent', 'battery_pct', 'battery_level',
                'soc', 'percent', 'percentage', 'level')


# 动捕坐标系 -> CARLA 地图坐标系的可选标定：
#   CARLADT_FLEET_ORIGIN="x,y"  平移到地图上的原点位置（米）
#   CARLADT_FLEET_YAW_DEG=0     绕原点旋转
#   CARLADT_FLEET_SCALE=1.0     缩放
ORIGIN = os.environ.get('CARLADT_FLEET_ORIGIN', '0,0')
YAW_DEG = float(os.environ.get('CARLADT_FLEET_YAW_DEG', '0'))
SCALE_X = float(os.environ.get('CARLADT_FLEET_SCALE_X', os.environ.get('CARLADT_FLEET_SCALE', '1')))
SCALE_Y = float(os.environ.get('CARLADT_FLEET_SCALE_Y', os.environ.get('CARLADT_FLEET_SCALE', '1')))


def _transform(x, y, yaw):
    """把动捕坐标映射到地图坐标。默认原样返回。"""
    ox, oy = (float(v) for v in ORIGIN.split(','))
    r = math.radians(YAW_DEG)
    sx, sy = x * SCALE_X, y * SCALE_Y
    return (ox + sx * math.cos(r) - sy * math.sin(r),
            oy + sx * math.sin(r) + sy * math.cos(r),
            yaw + r)


def _number(value):
    """只接受真正的数值（排除 bool）。"""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    if not math.isfinite(value):
        return None
    return float(value)


def _battery(item):
    """从桥返回的单车字典里取电量百分比，取不到返回 None。"""
    for key in BATTERY_KEYS:
        value = item.get(key)
        found = _number(value)
        if found is not None:
            return found
        if isinstance(value, dict):
            for sub in BATTERY_KEYS:
                nested = _number(value.get(sub))
                if nested is not None:
                    return nested
    return None


def resource_values(payload, now):
    if not isinstance(payload, dict):
        return None
    stamp = _number(payload.get('t'))
    if stamp is None or not 0 <= now - stamp <= RESOURCE_STALE_S:
        return None
    result = dict(t=stamp, source='vehicle', gpu_memory_kind=payload.get('gpu_memory_kind'))
    for key in ('cpu', 'memory_percent', 'gpu', 'gpu_memory_percent', 'disk_percent'):
        value = _number(payload.get(key))
        result[key] = max(0., min(100., value)) if value is not None else None
    for key in ('memory_used', 'memory_total', 'gpu_memory_used', 'gpu_memory_total', 'disk_used', 'disk_total'):
        value = _number(payload.get(key))
        result[key] = value if value is not None and value >= 0. else None
    return result


def update_speed(history, item):
    stamp, x, y = (_number(item.get(key)) for key in ('t', 'x', 'y'))
    if stamp is None or x is None or y is None:
        history.clear()
        return None
    if history and (stamp < history[-1][0] or stamp - history[-1][0] > STALE_S):
        history.clear()
    if not history or stamp > history[-1][0]:
        history.append((stamp, x, y))
    while len(history) > 2 and stamp - history[0][0] > .65:
        history.popleft()
    if len(history) < 2 or history[-1][0] - history[0][0] < .1:
        return None
    times = [point[0] - history[0][0] for point in history]
    mean = sum(times) / len(times)
    denominator = sum((value - mean) ** 2 for value in times)
    vx = sum((value - mean) * point[1] for value, point in zip(times, history)) / denominator
    vy = sum((value - mean) * point[2] for value, point in zip(times, history)) / denominator
    speed = math.hypot(vx, vy)
    return 0. if speed < .005 else speed


class FleetSource:
    """后台轮询 fleet 桥，缓存最新状态；断线时整组标记离线。"""

    def __init__(self, urls=None):
        self.urls = list(urls or URLS)
        self.lock = threading.Lock()
        self.vehicles = {}
        self.online = False
        self.error = None
        self.url = self.urls[0] if self.urls else None
        self.hosts = {}
        self.registrations = {}
        self.hidden = set()
        self.scene_order = {}
        self.monitors = {}
        self.resource_samples = {}
        self.speed_history = {}
        self.speeds = {}
        self.ping = {}
        self.apply_configuration(read_configuration())
        threading.Thread(target=self._loop, daemon=True).start()

    def apply_configuration(self, config):
        hidden = set(config['hidden'])
        registrations = config['vehicles']
        hosts = {**HOSTS, **{name: value['ip'] for name, value in registrations.items()}}
        hosts = {name: host for name, host in hosts.items() if name not in hidden}
        new_workers = []
        with self.lock:
            for name, stop in list(self.monitors.items()):
                if name not in hosts or hosts[name] != self.hosts.get(name):
                    stop.set()
                    self.monitors.pop(name)
                    for cache in (self.resource_samples, self.speed_history, self.speeds, self.ping):
                        cache.pop(name, None)
            for name, host in hosts.items():
                if name in self.monitors:
                    if registrations.get(name, {}).get('pose_topic') != self.registrations.get(name, {}).get('pose_topic'):
                        self.speed_history[name].clear()
                        self.speeds[name] = None
                    continue
                stop = threading.Event()
                self.monitors[name] = stop
                self.speed_history[name] = deque(maxlen=8)
                self.speeds[name] = None
                self.ping[name] = 0.0
                new_workers.append((name, host, stop))
            self.hosts = hosts
            self.registrations = registrations
            self.hidden = hidden
            self.scene_order = config['scene_order']
        for args in new_workers:
            threading.Thread(target=self._ping_loop, args=args, daemon=True).start()
            threading.Thread(target=self._resource_loop, args=args, daemon=True).start()

    def _resource_loop(self, name, host, stop):
        while not stop.is_set():
            try:
                with urllib.request.urlopen('http://%s:%d/resources' % (host, RESOURCE_PORT), timeout=.8) as response:
                    payload = json.load(response)
                payload['sample_t'], payload['t'] = payload.get('t'), time.time()
                if payload.get('car') == name and resource_values(payload, time.time()) is not None:
                    with self.lock:
                        if not stop.is_set():
                            self.resource_samples[name] = payload
            except (OSError, ValueError, TypeError, AttributeError):
                pass
            stop.wait(2.)

    @staticmethod
    def _ping_once(host):
        if not host:
            return False
        try:
            result = subprocess.run(
                ['ping', '-c', '1', '-W', str(PING_TIMEOUT), '-n', host],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return result.returncode == 0
        except (OSError, subprocess.SubprocessError):
            return False

    def _ping_loop(self, name, host, stop):
        while not stop.is_set():
            if self._ping_once(host) or self._ping_once(host):
                with self.lock:
                    if not stop.is_set():
                        self.ping[name] = time.time()
            stop.wait(PING_INTERVAL)

    def _poll(self):
        last_error = None
        for url in self.urls:
            try:
                with urllib.request.urlopen(url, timeout=1.2) as response:
                    payload = json.loads(response.read().decode('utf-8'))
                return payload, url, None
            except (OSError, ValueError) as exc:
                last_error = str(exc)[:160]
        return None, None, last_error

    def _loop(self):
        while True:
            payload, url, error = self._poll()
            with self.lock:
                if payload is not None:
                    vehicles = payload.get('vehicles') if isinstance(payload, dict) else None
                    self.vehicles = vehicles if isinstance(vehicles, dict) else {}
                    for name in self.speed_history:
                        item = self.vehicles.get(name)
                        self.speeds[name] = update_speed(self.speed_history[name], item if isinstance(item, dict) else {})
                    self.online = True
                    self.error = None
                    self.url = url
                else:
                    self.online = False
                    self.error = error
            time.sleep(0.2)

    def host_for(self, car):
        with self.lock:
            return self.hosts.get(car) if isinstance(car, str) else None

    def drive(self, car, linear, angular, steer=None, require_driver=False):
        """把键盘控制量转给 ROS 桥，由桥发布到 /<car>/cmd_vel。

        语义与车上 yahboom_keyboard 一致：linear 为 m/s，angular 为 rad/s，
        持续下发；桥侧另有 1 秒超时自动停车。
        """
        if not self.host_for(car):
            raise ValueError('未知车辆：' + str(car))
        # steer 为前轮转角（弧度）。车端 Ackman 驱动用 Twist.linear.y 承载转角，
        # 与线速度无关，所以原地也能打方向，倒车时方向不会反。
        body = {'car': car, 'linear': float(linear), 'angular': float(angular), 'require_driver': require_driver}
        if steer is not None:
            body['steer'] = float(steer)
        elif car == 'Rcar1':
            body['angular'] = max(-1.0, min(1.0, float(angular) / math.radians(35.0)))
        payload = json.dumps(body).encode('utf-8')
        request = urllib.request.Request(CMD_URL, data=payload, method='POST',
                                         headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(request, timeout=1.5) as response:
                return json.loads(response.read().decode('utf-8'))
        except urllib.error.HTTPError as exc:
            if exc.code == 409:
                raise ValueError('车端底盘控制节点尚未就绪') from exc
            raise ValueError('控制指令下发失败：' + str(exc)[:80]) from exc
        except (OSError, ValueError) as exc:
            raise ValueError('控制指令下发失败：' + str(exc)[:80])

    def snapshot(self):
        now = time.time()
        with self.lock:
            raw = dict(self.vehicles)
            online = self.online
            error = self.error
            url = self.url
            ping = dict(self.ping)
            resources = dict(self.resource_samples)
            speeds = dict(self.speeds)
            hosts = dict(self.hosts)
            registrations = dict(getattr(self, 'registrations', {}))
            scene_order = dict(getattr(self, 'scene_order', {}))
            detected = {name for name, item in raw.items() if isinstance(item, dict) and mocap_car_id(item.get('pose_topic')) == name}
            visible = (set(NAMES) | set(registrations) | detected) - getattr(self, 'hidden', set())
        rows = []
        for name in sorted(visible, key=car_order):
            registration = registrations.get(name, {})
            item = raw.get(name)
            item = item if isinstance(item, dict) else {}
            if registration and (not registration.get('pose_topic') or
                                 item.get('pose_topic') != registration.get('pose_topic')):
                item = {k: v for k, v in item.items() if k in ('battery', 'online')}
            stamp = _number(item.get('t'))
            fresh = stamp is not None and 0 <= now - stamp <= STALE_S
            flag = item.get('online')
            ros_online = bool(flag) if isinstance(flag, bool) else fresh
            reachable = (now - ping.get(name, 0.0)) <= PING_GRACE
            # 在线只看 ping：车没开机时动捕刚体仍被追踪，ROS 数据会一直「新鲜」，
            # 用它做兜底会把关机的车误判成在线，所以只认 ping（带 3 秒宽限防抖动）
            resource = resource_values(resources.get(name), now)
            is_online = reachable or (bool(registration) and resource is not None)
            row = dict(id=name,
                       label=registration.get('label', LABELS.get(name, name)),
                       registered=name not in NAMES and name in registrations,
                       ssh_username=registration.get('username', 'sunrise'),
                       mocap_setup=registration.get('mocap_setup', 'existing'),
                       chassis_setup=registration.get('chassis_setup', 'existing'),
                       camera_setup=registration.get('camera_setup', 'existing'),
                       online=is_online,
                       ping=reachable,
                       ros=ros_online,
                       host=hosts.get(name),
                       pose_topic=registration.get("pose_topic", item.get('pose_topic') or default_pose(name)), pose_valid=False, pose_timestamp=stamp,
                       battery=_battery(item),
                       x=None, y=None, yaw=None,
                       mocap_x=None, mocap_y=None, mocap_yaw=None,
                       mocap_center_x=None, mocap_center_y=None, v=None,
                       resources=resource if is_online else None,
                       length=CAR_LEN, width=CAR_WID)
            if fresh:
                x_m = _number(item.get('x'))
                y_m = _number(item.get('y'))
                yaw = _number(item.get('yaw'))
                if x_m is not None and y_m is not None and yaw is not None:
                    # 地图系：供平面图绘制与 CARLA 侧使用
                    center_x, center_y = rigid_to_center(name, x_m, y_m, yaw)
                    x_map, y_map, yaw_map = mocap_to_map(center_x, center_y, yaw)
                    row.update(pose_valid=True, x=x_map,
                               y=y_map,
                               yaw=yaw_map,
                               mocap_center_x=center_x, mocap_center_y=center_y,
                               # 保留 VRPN 原始参考点供记录与诊断。
                               mocap_x=round(x_m, 4),
                               mocap_y=round(y_m, 4),
                               mocap_yaw=round(yaw, 4))
                    measured = _number(item.get('v'))
                    row['v'] = abs(measured) if measured is not None else speeds.get(name)
            rows.append(row)
        return dict(online=online,
                    scene_order=scene_order,
                    error=error,
                    url=url,
                    online_count=sum(1 for row in rows if row['online']),
                    vehicles=rows)
