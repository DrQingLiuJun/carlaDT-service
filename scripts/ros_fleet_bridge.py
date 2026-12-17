#!/usr/bin/env python3
"""ROS 2 物理车桥：订阅动捕与电量话题，通过 HTTP 提供给 carlaDT-service。

在 ros:humble 容器里运行：

    docker run -d --name carladt-fleet --restart unless-stopped --network host \\
      -v /home/d223/carlaDT-service/scripts:/app:ro \\
      ros:humble-ros-base bash -lc 'source /opt/ros/humble/setup.bash && python3 /app/ros_fleet_bridge.py'

接口：
    GET /fleet    {"vehicles": {"Rcar1": {"x","y","yaw","t","online","battery"}, ...}}
    GET /topics   已发现的话题，便于排查
    GET /health   {"ok": true}

话题自动发现：
    位姿  /vrpn_mocap/<车名>/pose（也接受 <车名>/pose、/vrpn_mocap/<车名>/pose_stamped）
    电量  名称含 voltage/battery/bms/soc/power 的话题；
          支持 sensor_msgs/BatteryState（percentage）与 std_msgs 数值。
          名称含 voltage 的数值按 CARLADT_BATT_FULL_V / CARLADT_BATT_EMPTY_V 线性折算成百分比。
"""
import json
import math
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from vehicle_registry import BUILT_IN_CARS, CAR_ID, VRPN_PREFIX, default_pose, mocap_car_id, read_configuration

CARS = BUILT_IN_CARS
HTTP_PORT = int(os.environ.get('CARLADT_FLEET_PORT', '8790'))
STALE_S = float(os.environ.get('CARLADT_FLEET_STALE', '2.0'))
BATTERY_STALE_S = float(os.environ.get('CARLADT_BATTERY_STALE', '3.0'))

# 电压 -> 电量百分比（3S 锂电池默认曲线，可整体覆盖）
#   CARLADT_BATT_CURVE="12.60:100,12.30:90,12.00:80,11.70:60,11.40:40,11.10:25,10.80:10,10.50:0"
DEFAULT_CURVE = '12.60:100,12.30:90,12.00:80,11.70:60,11.40:40,11.10:25,10.80:10,10.50:0'


def _parse_curve(raw):
    points = []
    for part in (raw or '').split(','):
        if ':' in part:
            volt, pct = part.split(':', 1)
            try:
                points.append((float(volt), float(pct)))
            except ValueError:
                continue
    points.sort(key=lambda p: p[0])
    return points


BATT_CURVE = _parse_curve(os.environ.get('CARLADT_BATT_CURVE', DEFAULT_CURVE))


def _voltage_to_percent(volts, curve=None):
    """按分段线性曲线把电压折算成 0-100 的电量百分比。"""
    curve = curve or BATT_CURVE
    if not curve or volts is None:
        return None
    if volts <= curve[0][0]:
        return max(0.0, min(100.0, curve[0][1]))
    if volts >= curve[-1][0]:
        return max(0.0, min(100.0, curve[-1][1]))
    for (v0, p0), (v1, p1) in zip(curve, curve[1:]):
        if v0 <= volts <= v1:
            if v1 == v0:
                return p1
            return p0 + (volts - v0) * (p1 - p0) / (v1 - v0)
    return None
BATT_FULL_V = float(os.environ.get('CARLADT_BATT_FULL_V', '12.6'))
BATT_EMPTY_V = float(os.environ.get('CARLADT_BATT_EMPTY_V', '10.8'))
# 动捕位置单位换算：VRPN 这里给的是毫米，地图标定用的是米
MOCAP_SCALE = float(os.environ.get('CARLADT_MOCAP_SCALE', '0.001'))

POSE_TYPES = {'geometry_msgs/msg/PoseStamped', 'geometry_msgs/msg/PoseWithCovarianceStamped', 'geometry_msgs/msg/Pose'}
BATTERY_TYPE_RE = re.compile(r'BatteryState$')
NUMERIC_TYPES = {'std_msgs/msg/Float32', 'std_msgs/msg/Float64', 'std_msgs/msg/Int32', 'std_msgs/msg/Int16', 'std_msgs/msg/Int8', 'std_msgs/msg/UInt16'}
BATTERY_TOPIC_RE = re.compile(r'(voltage|battery|bms|soc|power)', re.IGNORECASE)


def _finite(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _yaw_from_quaternion(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _pose_of(msg):
    pose = getattr(msg, 'pose', msg)
    pose = getattr(pose, 'pose', pose)  # PoseWithCovariance -> Pose
    position = getattr(pose, 'position', None)
    if position is None:
        return None
    x = _finite(position.x)
    y = _finite(position.y)
    orientation = getattr(pose, 'orientation', None)
    if x is None or y is None or orientation is None:
        return None
    return x, y, _yaw_from_quaternion(orientation)


def _battery_of(msg, topic):
    percentage = getattr(msg, 'percentage', None)
    value = _finite(percentage)
    if value is not None:
        # BatteryState 约定 0..1；部分实现直接给 0..100
        return value * 100.0 if -1.0 <= value <= 1.0 else value
    data = _finite(getattr(msg, 'data', None))
    if data is None:
        return None
    if 'volt' in topic.lower():
        return _voltage_to_percent(data)
    return max(0.0, min(100.0, data))


class FleetBridge(Node):
    def __init__(self):
        super().__init__('carladt_fleet_bridge')
        self.lock = threading.RLock()
        self.poses = {}      # car -> (x, y, yaw, t)
        self.batteries = {}  # car -> (percent, t)
        self.battery_global = None
        self.topics = {}     # topic -> type（供 /topics 诊断）
        self._subscribed = set()
        self.registrations = {}
        self.visible_cars = CARS
        self.pose_subscriptions = {}
        self.mocap_pose_topics = []
        # 键盘控制：每辆车一个 /RcarN/cmd_vel 发布器 + 心跳超时自动停车
        self.cmd_pubs = {}
        self.cmd_last = {}   # car -> (linear, angular, monotonic 时刻)
        self.create_timer(2.0, self._discover)
        self.create_timer(0.2, self._watchdog)

    # ---------- 键盘控制 ----------
    def publish_cmd(self, car, linear, angular, steer=None):
        """向 /<car>/cmd_vel 发布 Twist（与车上 yahboom_keyboard 同语义）。"""
        with self.lock:
            publisher = self.cmd_pubs.get(car)
            if publisher is None:
                publisher = self.create_publisher(Twist, '/%s/cmd_vel' % car, 10)
                self.cmd_pubs[car] = publisher
            message = Twist()
            message.linear.x = float(linear)
            message.angular.z = float(angular)
            # 前轮转角与线速度无关，倒车时也保持方向。
            message.linear.y = float(steer or 0.0)
            self.cmd_last[car] = (message.linear.x, message.angular.z, message.linear.y, time.monotonic())
            publisher.publish(message)
        return {'car': car, 'linear': message.linear.x, 'angular': message.angular.z,
                'steer': message.linear.y}

    def _watchdog(self):
        """超过 1 秒没有新的控制指令就发零速，避免网页断开后小车失控。"""
        now = time.monotonic()
        with self.lock:
            stale = [car for car, (lin, ang, steer, at) in self.cmd_last.items()
                     if now - at > 1.0 and max(abs(lin), abs(ang), abs(steer)) > 1e-6]
            for car in stale:
                self.publish_cmd(car, 0.0, 0.0, 0.0)
                self.get_logger().warn('%s 控制指令超时，已自动停车' % car)

    # ---------- 话题发现 ----------
    def _discover(self):
        try:
            found = self.get_topic_names_and_types()
        except Exception as exc:  # noqa: BLE001 - 图查询失败不应终止桥
            self.get_logger().warn('话题查询失败：%s' % exc)
            return
        try:
            config = read_configuration()
        except (OSError, ValueError):
            return
        registrations = config['vehicles']
        topics = {name: types[0] for name, types in found if types}
        pose_topics = sorted(name for name, kind in topics.items()
                             if name.startswith(VRPN_PREFIX) and kind in POSE_TYPES and self.count_publishers(name))
        detected = [car for topic in pose_topics if (car := mocap_car_id(topic))]
        cars = tuple(car for car in dict.fromkeys((*CARS, *registrations, *detected)) if car not in config['hidden'])
        bindings = {}
        for car in cars:
            row = registrations.get(car)
            preferred = row.get('pose_topic') if row is not None else default_pose(car)
            if preferred in pose_topics:
                bindings[car] = preferred
            elif row is None:
                legacy = next((name for name in pose_topics if mocap_car_id(name) == car), None)
                if legacy:
                    bindings[car] = legacy
        with self.lock:
            self.topics = topics
            self.mocap_pose_topics = pose_topics
            self.registrations = registrations
            self.visible_cars = cars
        for car, (topic, subscription) in list(self.pose_subscriptions.items()):
            if bindings.get(car) != topic:
                self.destroy_subscription(subscription)
                self.pose_subscriptions.pop(car)
                with self.lock:
                    self.poses.pop(car, None)
        for car, topic in bindings.items():
            if car not in self.pose_subscriptions:
                subscription = self._subscribe_pose(topic, topics[topic], car)
                if subscription is not None:
                    self.pose_subscriptions[car] = topic, subscription
        namespaces = {car.lower(): car for car in cars}
        for name, kind in topics.items():
            if name in self._subscribed or not BATTERY_TOPIC_RE.search(name):
                continue
            if not BATTERY_TYPE_RE.search(kind) and kind not in NUMERIC_TYPES:
                continue
            parts = name.split('/')
            car = next((namespaces[part.lower()] for part in parts if part.lower() in namespaces), None)
            if car or not any(CAR_ID.fullmatch(part) for part in parts):
                self._subscribe_battery(name, kind, car)

    def _create(self, topic, kind, callback, remember=True):
        try:
            msg_type = get_message(kind)
        except (ImportError, AttributeError) as exc:
            self.get_logger().warn('无法导入 %s：%s' % (kind, exc))
            return None
        # BEST_EFFORT 订阅可兼容 RELIABLE 发布者；动捕/VPN 类话题通常是 best effort
        subscription = self.create_subscription(msg_type, topic, callback, qos_profile_sensor_data)
        if remember:
            with self.lock:
                self._subscribed.add(topic)
        self.get_logger().info('订阅 %s (%s)' % (topic, kind))
        return subscription

    def _subscribe_pose(self, topic, kind, car):
        def callback(msg, car=car):
            parsed = _pose_of(msg)
            if parsed is None:
                return
            x, y, yaw = parsed
            with self.lock:
                self.poses[car] = (x * MOCAP_SCALE, y * MOCAP_SCALE, yaw, time.time(), topic)
        return self._create(topic, kind, callback, remember=False)

    def _subscribe_battery(self, topic, kind, car):
        def callback(msg, topic=topic, car=car):
            value = _battery_of(msg, topic)
            if value is None:
                return
            now = time.time()
            with self.lock:
                if car:
                    self.batteries[car] = (value, now)
                else:
                    self.battery_global = (value, now, topic)
        self._create(topic, kind, callback)

    # ---------- 快照 ----------
    def _single_publisher(self, topic):
        """全局话题是否只可能来自一辆车（发布者 ≤ 1）。"""
        try:
            return self.count_publishers(topic) <= 1
        except Exception:  # noqa: BLE001 - 图查询失败按不可归属处理
            return False

    def snapshot(self):
        now = time.time()
        with self.lock:
            poses = dict(self.poses)
            batteries = dict(self.batteries)
            global_battery = self.battery_global
            cars = self.visible_cars
        vehicles = {}
        for car in cars:
            pose = poses.get(car)
            pose_fresh = pose is not None and now - pose[3] <= STALE_S
            own = batteries.get(car)
            own_fresh = own is not None and now - own[1] <= BATTERY_STALE_S
            # 在线 = 该车有 ROS 数据在更新（动捕位姿或自身电量话题）
            online = pose_fresh or own_fresh
            battery = own if own_fresh else None
            # 未按车命名的全局话题（如 /voltage）只有在「只有一个发布者」时才可确定归属；
            # 多辆车同时发布同一个 /voltage 时无法区分来源，宁可不显示也不张冠李戴。
            if car in CARS and battery is None and pose_fresh and global_battery is not None \
                    and now - global_battery[1] <= BATTERY_STALE_S \
                    and self._single_publisher(global_battery[2]):
                battery = global_battery
            entry = {'online': online}
            if pose_fresh:
                entry.update(x=pose[0], y=pose[1], yaw=pose[2], t=pose[3], pose_topic=pose[4])
            if battery is not None:
                entry['battery'] = round(battery[0], 2)
            vehicles[car] = entry
        return {'ts': now, 'vehicles': vehicles}

    def topic_dump(self):
        with self.lock:
            info = {'subscribed': sorted(self._subscribed), 'topics': dict(self.topics),
                    'mocap_pose_topics': list(self.mocap_pose_topics)}
            global_battery = self.battery_global
        if global_battery is not None:
            topic = global_battery[2]
            try:
                publishers = self.count_publishers(topic)
            except Exception:  # noqa: BLE001
                publishers = None
            info['global_battery'] = {'topic': topic, 'publishers': publishers,
                                      'percent': round(global_battery[0], 2),
                                      'attributable': publishers is not None and publishers <= 1}
        return info


BRIDGE = None


class Handler(BaseHTTPRequestHandler):
    def _send(self, payload, status=200):
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):  # noqa: N802 - BaseHTTPRequestHandler 约定
        path = self.path.split('?', 1)[0]
        if path != '/cmd':
            self._send({'error': 'not found'}, 404)
            return
        try:
            length = int(self.headers.get('Content-Length') or 0)
            payload = json.loads(self.rfile.read(length).decode('utf-8')) if length else {}
        except (ValueError, OSError):
            self._send({'error': 'bad json'}, 400)
            return
        car = payload.get('car')
        if not BRIDGE or car not in BRIDGE.visible_cars:
            self._send({'error': 'unknown car'}, 400)
            return
        try:
            linear = float(payload.get('linear') or 0.0)
            angular = float(payload.get('angular') or 0.0)
            steer = float(payload.get('steer') or 0.0)
        except (TypeError, ValueError):
            self._send({'error': 'bad value'}, 400)
            return
        if not all(map(math.isfinite, (linear, angular, steer))) or abs(linear) > 1.0 or abs(angular) > 5.0 or abs(steer) > math.pi / 6 + 1e-6:
            self._send({'error': 'command exceeds vehicle limits'}, 400)
            return
        if payload.get('require_driver') and not BRIDGE.count_subscribers(f'/{car}/cmd_vel'):
            self._send({'error': 'chassis driver not ready'}, 409)
            return
        result = BRIDGE.publish_cmd(car, linear, angular, steer)
        self._send({'ok': True, **result})

    def do_GET(self):  # noqa: N802 - BaseHTTPRequestHandler 约定
        path = self.path.split('?', 1)[0]
        if path == '/fleet':
            self._send(BRIDGE.snapshot() if BRIDGE else {'ts': time.time(), 'vehicles': {}})
        elif path == '/topics':
            self._send(BRIDGE.topic_dump() if BRIDGE else {})
        elif path in ('/health', '/'):
            self._send({'ok': True, 'node': 'carladt_fleet_bridge'})
        else:
            self._send({'error': 'not found'}, 404)

    def log_message(self, fmt, *args):
        pass


def main():
    global BRIDGE
    rclpy.init()
    BRIDGE = FleetBridge()
    server = ThreadingHTTPServer(('0.0.0.0', HTTP_PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print('fleet bridge listening on :%d (ROS_DOMAIN_ID=%s)' % (HTTP_PORT, os.environ.get('ROS_DOMAIN_ID', '0')), flush=True)
    try:
        rclpy.spin(BRIDGE)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        BRIDGE.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
