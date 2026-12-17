#!/usr/bin/env python3
"""JSON-lines CARLA adapter. Native interpreter only; no ASGI dependencies.

Explicit actor ownership, one world tick owner, CARLA virtual vehicle,
navigation reset and manual-input watchdog. Explicit rebuild clears dynamic scene actors.
"""
import sys,os,json,time,math,threading,queue,signal,copy,subprocess
from pathlib import Path
from collections import deque

# CARLA 原生客户端在源码树的 PythonAPI 里，解释器本身不带这个包。
# 支持两种形态：dist 下的 .egg / .whl（直接加进 sys.path），或已解包的 carla 目录。
_CARLA_API = os.environ.get('CARLADT_CARLA_API', '/home/d223/carla/PythonAPI/carla')
_candidates = []
for _base in (Path(_CARLA_API) / 'dist', Path(_CARLA_API) / 'dist-scipy'):
    if _base.is_dir():
        _candidates += sorted(str(f) for f in _base.glob('carla-*.egg'))
        _candidates += sorted(str(f) for f in _base.glob('carla-*.whl'))
if (_candidates and not any(c in sys.path for c in _candidates)):
    sys.path.insert(0, _candidates[0])
if str(_CARLA_API) not in sys.path:
    sys.path.append(str(_CARLA_API))

import carla
import numpy as np
from bisect import bisect_right
try:from backend.algorithm_profiles import LANE_RULES,selection,server_values
except ModuleNotFoundError:from algorithm_profiles import LANE_RULES,selection,server_values
try:from backend.planning_cancel import PlanningCancelled, cancellation_scope, check_cancelled
except ModuleNotFoundError:from planning_cancel import PlanningCancelled, cancellation_scope, check_cancelled
try:from backend.native_map import extract_map
except ModuleNotFoundError:from native_map import extract_map
try:from backend.navigation_limits import actor_route_speed,adaptive_overtake_speed,corner_speed_kmh,curvature_for_steering,following_limit,gap_opening_speed_kmh,overtake_speed_profile,physical_curvature_in_map,smooth_fraction,start_delay_remaining,synchronized_corner_profile,synchronized_launch_limit,steering_for_curvature,virtual_actor_limits
except ModuleNotFoundError:from navigation_limits import actor_route_speed,adaptive_overtake_speed,corner_speed_kmh,curvature_for_steering,following_limit,gap_opening_speed_kmh,overtake_speed_profile,physical_curvature_in_map,smooth_fraction,start_delay_remaining,synchronized_corner_profile,synchronized_launch_limit,steering_for_curvature,virtual_actor_limits
try:from backend.trajectory_control import tracking_steer,terminal_state,plan_body_route,steering_scale
except ModuleNotFoundError:from trajectory_control import tracking_steer,terminal_state,plan_body_route,steering_scale
try:from backend.lane_route import resolve_goal
except ModuleNotFoundError:from lane_route import resolve_goal
try:from backend.maneuver_route import Roadmap,gears
except ModuleNotFoundError:from maneuver_route import Roadmap,gears
try:from backend.planning_map import body_polygon,load_region,validate_swept_region
except ModuleNotFoundError:from planning_map import body_polygon,load_region,validate_swept_region
try:from backend.traffic_rules import LaneRules,load_rules
except ModuleNotFoundError:from traffic_rules import LaneRules,load_rules
try:from backend.route_mode import uses_lane_centerline
except ModuleNotFoundError:from route_mode import uses_lane_centerline
try:from backend.local_maneuver import join_detour,oncoming_detour,oncoming_threat,parked_contact,parked_detour,predicted_clearance,straight_anchor
except ModuleNotFoundError:from local_maneuver import join_detour,oncoming_detour,oncoming_threat,parked_contact,parked_detour,predicted_clearance,straight_anchor

ROOT=Path(__file__).resolve().parents[1];RUNTIME=ROOT/'runtime';RUNTIME.mkdir(exist_ok=True)
COMMANDS=queue.Queue();OUTPUT_LOCK=threading.Lock()
CANCELLED_PLANS=deque(maxlen=128)
def emit(message):
    with OUTPUT_LOCK:print(json.dumps(message,allow_nan=False),flush=True)
def event(message,level='info'):emit(dict(type='event',message=message,level=level,timestamp=time.time()))
def wrap(v):return (v+math.pi)%(2*math.pi)-math.pi


def car_name(actor_id):
    return {'ego': 'Rcar1', 'obstacle-1': 'Rcar2', 'obstacle-2': 'Rcar3'}.get(actor_id, actor_id)


def velocity(a):
    v=a.get_velocity();return math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)


def body_center_offset(actor, yaw):
    location = getattr(getattr(actor, 'bounding_box', None), 'location', None)
    if location is None:
        return 0.0, 0.0
    c, s = math.cos(yaw), math.sin(yaw)
    return location.x * c - location.y * s, location.x * s + location.y * c


def body_center(actor, transform):
    dx, dy = body_center_offset(actor, math.radians(transform.rotation.yaw))
    return transform.location.x + dx, transform.location.y + dy


def set_body_center(actor, transform, x, y, yaw):
    dx, dy = body_center_offset(actor, math.radians(yaw))
    transform.location.x, transform.location.y, transform.rotation.yaw = x - dx, y - dy, yaw
    actor.set_transform(transform)


def pose(a):
    tf, v = a.get_transform(), a.get_velocity()
    yaw, yaw_rate = math.radians(tf.rotation.yaw), math.radians(a.get_angular_velocity().z)
    dx, dy = body_center_offset(a, yaw)
    vx, vy = v.x - yaw_rate * dy, v.y + yaw_rate * dx
    c, s = math.cos(yaw), math.sin(yaw)
    return dict(x=tf.location.x + dx, y=tf.location.y + dy, yaw=yaw, v=math.hypot(vx, vy), vx=vx, vy=vy, forward_speed=vx*c + vy*s, lateral_speed=-vx*s + vy*c, yaw_rate=yaw_rate, length=2*a.bounding_box.extent.x, width=2*a.bounding_box.extent.y)


def vehicle_gap(a,b):
    def polygon(actor):
        tf=actor.get_transform();bb=actor.bounding_box;c=math.cos(math.radians(tf.rotation.yaw));s=math.sin(math.radians(tf.rotation.yaw))
        return [(tf.location.x+c*(x+bb.location.x)-s*(y+bb.location.y),tf.location.y+s*(x+bb.location.x)+c*(y+bb.location.y)) for x,y in [(-bb.extent.x,-bb.extent.y),(bb.extent.x,-bb.extent.y),(bb.extent.x,bb.extent.y),(-bb.extent.x,bb.extent.y)]]
    p,q=polygon(a),polygon(b);separated=False
    for poly in [p,q]:
        for i in range(4):
            x,y=poly[i];xx,yy=poly[(i+1)%4];nx,ny=-(yy-y),xx-x
            u=[px*nx+py*ny for px,py in p];v=[px*nx+py*ny for px,py in q]
            if max(u)<min(v) or max(v)<min(u):separated=True
    if not separated:return 0.
    best=float('inf')
    for src,dst in [(p,q),(q,p)]:
        for x,y in src:
            for i in range(4):
                ax,ay=dst[i];bx,by=dst[(i+1)%4];dx,dy=bx-ax,by-ay
                u=max(0.,min(1.,((x-ax)*dx+(y-ay)*dy)/max(1e-10,dx*dx+dy*dy)))
                best=min(best,math.hypot(x-ax-u*dx,y-ay-u*dy))
    return best


class Worker:
    def __init__(self):
        self.client=None;self.world=None;self.actors={};self.specs={};self.agents={};self.routes={};self.route_index={};self.disconnected=False;self.endpoint=None
        self.status='ready';self.config={};self.owns_clock=False;self.original_settings=None;self.camera=None;self.camera_queue=queue.Queue(maxsize=3)
        self.camera_view='follow';self.camera_cache={};self.last_camera_frame=None;self.video=None;self.video_path=None;self.video_frames=0;self.last_manual=0.;self.control={};self.epoch=None;self.last_emit=0.;self.shutdown=False;self.brake_steps=0;self.client_info={};self.collision_sensor=None;self.collisions=deque(maxlen=256)


    def replay_step(self, key, actor, is_ego):
        """沿倒序轨迹倒车，并用记录的起点完整位姿判定完成。"""
        path = self.replay.get(key) or []
        if not path:
            actor.apply_control(carla.VehicleControl(brake=1.))
            return False
        transform = actor.get_transform()
        x, y = body_center(actor, transform)
        yaw = math.radians(transform.rotation.yaw)
        goal_x, goal_y = path[-1][:2]
        goal_yaw = math.radians(path[-1][2]) if len(path[-1]) > 2 else yaw
        remain = math.hypot(goal_x - x, goal_y - y)
        heading_error = wrap(goal_yaw - yaw)
        i = self.replay_i.get(key, 0)

        while i < len(path) - 1 and math.hypot(path[i][0] - x, path[i][1] - y) < 0.8:
            i += 1
        self.replay_i[key] = i
        position_tolerance = max(0.05, min(0.12, self.config.get('arrival_distance', 0.5) * 0.25))
        heading_tolerance = math.radians(2.5)
        speed = velocity(actor)
        if remain <= 0.25 and speed < 0.15:
            start_transform = self.__dict__.get('run_start_transforms', {}).get(key)
            if start_transform is not None:
                actor.set_transform(start_transform)
            else:
                set_body_center(actor, transform, goal_x, goal_y, math.degrees(goal_yaw))
            actor.apply_control(carla.VehicleControl(brake=1.))
            if is_ego:self.control.update(throttle=0.,brake=1.,steer=0.,reverse=True)
            return True
        if remain < 1.5 and speed >= 0.15:
            actor.apply_control(carla.VehicleControl(brake=0.8))
            if is_ego:self.control.update(throttle=0.,brake=0.8,steer=0.,reverse=True)
            return False
        if remain <= position_tolerance and abs(heading_error) <= heading_tolerance:
            actor.apply_control(carla.VehicleControl(brake=1.))
            if is_ego:self.control.update(throttle=0.,brake=1.,steer=0.,reverse=True)
            return speed < 0.15

        # 根据剩余路程缩短前视距离，并同时跟踪轨迹位置和记录航向。
        lookahead = max(0.7, min(2.5, remain))
        tgt = path[i]
        j, traversed = i, 0.0
        while j < len(path) - 1 and traversed < lookahead:
            traversed += math.hypot(path[j + 1][0] - path[j][0], path[j + 1][1] - path[j][1])
            j += 1
        tgt = path[j]

        dx, dy = tgt[0] - x, tgt[1] - y
        local_x = dx * math.cos(yaw) + dy * math.sin(yaw)
        local_y = -dx * math.sin(yaw) + dy * math.cos(yaw)
        dist = max(0.5, math.hypot(dx, dy))
        alpha = math.atan2(local_y, -local_x)
        try:
            wheelbase = self.trajectories[key][2]
            max_steer = math.radians(max(self.trajectories[key][3], 1.0))
        except (AttributeError, KeyError, IndexError, TypeError):
            wheelbase, max_steer = 2.15, math.radians(30.0)
        target_yaw = math.radians(tgt[2]) if len(tgt) > 2 else goal_yaw
        path_heading_error = wrap(target_yaw - yaw)
        heading_gain = 1.0 if remain >= 2.5 else 1.0 + 2.0 * (2.5 - remain) / 2.5
        delta = math.atan2(2.0 * wheelbase * math.sin(alpha), dist) - math.atan2(wheelbase * path_heading_error * heading_gain, max(0.7, dist))
        if key == 'ego' and hasattr(self, 'track_widths') and key in self.track_widths:
            curvature = math.tan(delta) / wheelbase
            inner = math.atan2(wheelbase * abs(curvature), max(.05, 1.0 - self.track_widths[key] * abs(curvature) / 2.0))
            delta = math.copysign(inner, curvature)
        steer = max(-1.0, min(1.0, delta / max_steer))

        speed = velocity(actor)
        correction_distance = max(remain - position_tolerance, min(0.6, abs(heading_error) * 1.5)) if abs(heading_error) > heading_tolerance else max(0.0, remain - position_tolerance)
        target_speed = min(5.0 / 3.6, self.config.get('return_speed_kmh', 8.0) / 3.6, math.sqrt(2.0 * 0.08 * correction_distance))
        if speed > target_speed + 0.01:
            brake = max(0.25, min(0.8, 0.25 + (speed - target_speed) * 0.45))
            actor.apply_control(carla.VehicleControl(brake=brake, steer=steer))
            if is_ego:
                self.control.update(throttle=0., brake=brake, steer=steer, reverse=True)
            return False

        base = 0.55 if remain > 5.0 else 0.45 if remain > 2.5 else 0.34 if remain > 1.0 else 0.22
        stuck = self.__dict__.setdefault('replay_stuck', {})
        if speed * 3.6 < 0.6:
            stuck[key] = stuck.get(key, 0) + 1
        else:
            stuck[key] = 0
        throttle = min(base, max(0.06, target_speed / 3.0 + (target_speed - speed) * 0.15))
        if remain > 1.0:throttle=min(0.85,throttle+0.10*min(stuck.get(key,0),4))

        ctl = carla.VehicleControl()
        ctl.reverse = True
        ctl.throttle = throttle
        ctl.brake = 0.0
        ctl.steer = steer
        ctl.manual_gear_shift = True
        ctl.gear = -1
        actor.apply_control(ctl)
        if is_ego:
            self.control.update(throttle=-ctl.throttle, brake=0.0, steer=steer, reverse=True)
        return False

    def frame_spectator(self, bbox):
        """把 CARLA 观察者相机摆到地图中心正上方，俯视时刚好框住整张地图。

        bbox = [xmin, ymin, xmax, ymax]（地图坐标，米）。
        高度按实测比例标定：z = 0.5695 * 长边（1280x720 窗口、UE 默认视场角下，
        地图边缘刚好贴住画面左右两侧）。长边保持水平，因此 yaw 取 90 或 0。
        """
        x0, y0, x1, y1 = [float(v) for v in bbox]
        w, h = x1 - x0, y1 - y0
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        long_side = max(w, h)
        yaw = 270.0 if w >= h else 180.0   # 与地图+X 对齐后再转 180°，方向与实际一致
        z = float(os.environ.get('CARLADT_SPECTATOR_K', '0.5695')) * long_side
        spectator = self.world.get_spectator()
        spectator.set_transform(carla.Transform(
            carla.Location(x=cx, y=cy, z=z),
            carla.Rotation(pitch=-90.0, yaw=yaw, roll=0.0)))
        framed = dict(center=[cx, cy], height=z, yaw=yaw, span=long_side)
        self.framed_spectator = framed
        return framed


    def tune_climb(self, actor):
        """让车辆能碾过几厘米的小台阶/路缘。

        默认轮胎半径偏小、悬挂行程偏短，轮子一顶到 5 cm 的路缘就被挡住。
        这里把轮胎半径、悬挂行程、抓地力和扭矩略作上调，属于车辆自身的
        物理参数，不改变碰撞体的整体尺寸。
        """
        try:
            pc = actor.get_physics_control()
            for w in pc.wheels:
                w.radius = min(w.radius + 0.06, 0.50)
                w.suspension_travel = max(w.suspension_travel, 0.40)
                w.suspension_stiffness = max(w.suspension_stiffness, 60.0)
                w.suspension_damping_ratio = max(w.suspension_damping_ratio, 0.9)
                w.tire_friction = max(w.tire_friction, 3.2)
                w.damping_rate = min(w.damping_rate, 0.20)
            pc.max_rpm = max(pc.max_rpm, 6000.0)
            pc.mass = max(pc.mass, 1000.0)
            actor.apply_physics_control(pc)
        except Exception as exc:
            event('越障参数设置失败：' + str(exc))

    def tune_steering(self, actor, inner_limit_deg=35.0):
        """Expose inner-wheel Ackermann authority and full low-speed steering."""
        physics = actor.get_physics_control()
        wheels = list(physics.wheels)
        for wheel in wheels:
            if wheel.max_steer_angle > 0.0:
                wheel.max_steer_angle = inner_limit_deg
        physics.wheels = wheels
        physics.steering_curve = [carla.Vector2D(0.0, 1.0), carla.Vector2D(20.0, 1.0), carla.Vector2D(60.0, 0.8), carla.Vector2D(120.0, 0.7)]
        actor.apply_physics_control(physics)
        return physics

    def escape_control(self, rec):
        """卡住后的脱困动作：倒车 + 打方向，换个角度再上。"""
        rec['recover'] = rec['recover'] - 1
        ctl = carla.VehicleControl()
        ctl.reverse = True
        ctl.throttle = 0.75
        ctl.steer = rec['steer']
        ctl.manual_gear_shift = True
        ctl.gear = -1
        return ctl

    def require_world(self):
        if self.world is None or self.disconnected:raise ValueError('CARLA连接已断开，请重新连接')
    def connect(self,host,port):
        if self.owns_clock and not self.disconnected:raise ValueError('请先停止当前任务')
        if self.actors and self.endpoint and self.endpoint!=(host,port):raise ValueError('切换服务器前请先清理当前自有actor')
        c=carla.Client(host,port);c.set_timeout(6.);version=c.get_server_version();local=c.get_client_version()
        # 若上一次会话异常退出，世界可能停在同步模式且无人推进，
        # 此时所有 RPC 都会卡到超时。连接时先强制切回异步。
        try:
            _w=c.get_world();_st=_w.get_settings()
            if _st.synchronous_mode:
                _st.synchronous_mode=False;_st.fixed_delta_seconds=None
                _w.apply_settings(_st)
                event('检测到世界处于同步模式且无人推进，已切回异步','warning')
        except RuntimeError as exc:
            event('检查世界时钟状态失败：'+str(exc),'warning')
        if version.split('-')[0]!=local.split('-')[0]:raise ValueError('原生客户端 '+local+' 与服务端 '+version+' 不匹配，请设置 CARLADT_CARLA_PYTHON')
        new_world=c.get_world()
        # 2000 端口一开始就监听，但 UE 还在加载地图/编译着色器，
        # 此时每个 RPC 都要等满超时。这里先把手感探测清楚，
        # 让「连接」阶段承担等待，而不是让「启动运行」莫名超时。
        _t0=time.monotonic();_ok=0;_probe=0.0
        while time.monotonic()-_t0<float(os.environ.get('CARLADT_READY_TIMEOUT','180')):
            _s=time.perf_counter()
            try:new_world.get_snapshot()
            except RuntimeError:time.sleep(.5);continue
            _d=time.perf_counter()-_s;_probe=max(_probe,_d)
            _ok=_ok+1 if _d<0.30 else 0
            if _ok>=3:break
            time.sleep(.4)
        event('CARLA 服务就绪探测：等待 %.1f 秒（最慢一次 RPC %.2f 秒）' % (time.monotonic()-_t0,_probe))
        if self.world and self.world.id!=new_world.id:
            self.actors={};self.specs={};self.camera=None;self.collision_sensor=None;self.owns_clock=False;self.original_settings=None
        self.client=c;self.world=new_world;self.disconnected=False;self.endpoint=(host,port);self.client_info=dict(server_version=version,client_version=local)
        if self.owns_clock:self.brake_all();self.restore();self.status='stopped'
        api=Path('/home/d223/carla/PythonAPI/carla') if version.startswith('0.9.13') else Path('/home/liumeng/deepseek_workspace/carla-0.9.16/PythonAPI/carla')
        sys.path.insert(0,str(api))
        bp=[]
        for b in self.world.get_blueprint_library().filter('vehicle.*'):
            bp.append(dict(id=b.id,colors=list(b.get_attribute('color').recommended_values) if b.has_attribute('color') else []))
        geo=extract_map(self.world.get_map())
        try:
            if os.environ.get('CARLADT_FRAME_SPECTATOR','1')!='0':
                self.frame_spectator(geo['bbox'])
        except Exception as exc:
            event('观察者相机设置失败：'+str(exc))
        return dict(self.client_info,map=self.world.get_map().name.split('/')[-1],geometry=geo,blueprints=sorted(bp,key=lambda x:x['id']),available_maps=[m.split('/')[-1] for m in c.get_available_maps()])
    def claim(self,allow_async=False):
        if self.owns_clock:return
        if os.environ.get('CARLADT_SYNC_MODE','0')=='0':
            # 异步模式：不抢占世界时钟，交给 CARLA 服务端按 max_fps 自主推进。
            # 省掉切换同步模式 + tick 探测的等待，控制循环改为"来一帧控一帧"。
            current=self.world.get_settings()
            if current.synchronous_mode:
                current.synchronous_mode=False;current.fixed_delta_seconds=None
                self.world.apply_settings(current)
            self.owns_clock=False
            event('已启用异步时钟模式（服务端自主推进仿真）')
            return
        current=self.world.get_settings()
        if current.synchronous_mode:raise ValueError('当前世界已有同步客户端；请先结束其运行，控制台不争抢tick')
        self.original_settings=current;settings=self.world.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=self.config.get('dt',.05)
        settings.substepping=True;settings.max_substep_delta_time=.01;settings.max_substeps=10;self.world.apply_settings(settings);self.owns_clock=True
        # A version string alone cannot certify a custom server build. Probe
        # that the clock really waits before accepting a timed experiment.
        try:
            a=self.world.tick(5.)
            deadline=time.monotonic()+1.
            while self.world.get_snapshot().frame<a and time.monotonic()<deadline:time.sleep(.002)
            time.sleep(.06);b=self.world.get_snapshot().frame
        except Exception:
            self.restore();raise
        if b!=a:
            self.restore()
            if allow_async:
                event('服务端自主推进仿真帧；手动驾驶使用服务端时钟，时窗实验不可启动','warning');return
            raise ValueError('CARLA同步时钟校验失败：未下发tick时帧号仍从 '+str(a)+' 推进到 '+str(b)+'。请使用支持同步模式的服务端，或停止外部tick源；车辆保持驻车')
    def restore(self):
        if self.owns_clock and self.original_settings:
            self.world.apply_settings(self.original_settings)
        self.owns_clock=False;self.original_settings=None
    def spawn(self,spec):
        self.require_world()
        if self.status in ['running','resetting','preparing','stopping','manual']:raise ValueError('运行中不能更新actor')
        key=spec['id'];old=self.actors.get(key)
        if old and old.is_alive:raise ValueError('此角色已有车辆；请使用导航归位，或先清理本控制台actor')
        bp=self.world.get_blueprint_library().find(spec['blueprint']);role=spec.get('role','obstacle')
        if bp.has_attribute('color'):bp.set_attribute('color','233,145,70' if role=='ego' else '221,65,80')
        if bp.has_attribute('role_name'):bp.set_attribute('role_name','carlaDT_'+key)
        loc=carla.Location(x=spec['x'],y=spec['y'],z=spec.get('z',.5));wp=self.world.get_map().get_waypoint(loc)
        z=max(loc.z,wp.transform.location.z+.4) if wp else loc.z
        a=self.world.try_spawn_actor(bp,carla.Transform(carla.Location(x=loc.x,y=loc.y,z=z),carla.Rotation(yaw=spec['yaw'])))
        if not a:raise ValueError('生成位置被占用或不适合此车辆，请在地图上重新选点')
        try:a.set_simulate_physics(True)
        except RuntimeError:pass
        self.tune_climb(a)
        self.tune_steering(a)
        set_body_center(a, a.get_transform(), spec['x'], spec['y'], spec['yaw'])
        a.apply_control(carla.VehicleControl(brake=1.));self.actors[key]=a;self.specs[key]=spec
        if role=='ego':
            self.collision_sensor=self.world.spawn_actor(self.world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=a)
            self.collision_sensor.listen(lambda e:self.collisions.append(dict(frame=e.frame,other=e.other_actor.type_id)))
        event('已生成 ' + car_name(key) + ' · actor ' + str(a.id))
        return dict(id=key, actor_id=a.id, pose=pose(a))
    def rebuild(self,config,actors,destroy_all=False):
        self.require_world()
        if self.owns_clock or self.status in ['running','resetting','preparing','stopping','manual']:
            raise ValueError('请先停止当前任务再重新生成车辆')
        self.destroy_owned()
        if destroy_all:
            # Dynamic scene actors only: keep spectator, signals and map infrastructure.
            dynamic=[a for a in self.world.get_actors() if a.type_id.startswith(('vehicle.','walker.','sensor.','controller.ai.walker'))]
            dynamic.sort(key=lambda a:0 if a.type_id.startswith(('sensor.','controller.')) else 1)
            for a in dynamic:
                if a.is_alive:
                    if a.type_id.startswith(('sensor.','controller.')):
                        try:a.stop()
                        except RuntimeError:pass
                    a.destroy()
        self.config=config;self.status='ready';self.agents={};self.routes={};self.route_index={};self.control={}
        self.epoch=None
        try:spawned=[self.spawn(sp) for sp in actors]
        except Exception:
            self.destroy_owned()
            raise
        event('场景车辆已全部在起点重新生成')
        return dict(status='ready',actors=spawned)

    def _effective_kinematic_limits(self, key):
        """Return consistent physical-car kinematic limits for both virtual and synchronized modes."""
        curvature,_,_=virtual_actor_limits(key,self.config.get('rcar2_map_scale',15.5))
        model=server_values(self.config,key,'kinematic')
        return curvature,model['max_yaw_rate'],model['overtake_speed_limit']

    def actor_parameter(self,key,category,name):
        algorithm=selection(self.config,key,category)
        value=server_values(self.config,key,algorithm)[name]
        return self.config[name] if value is None else value

    def virtual_parameters(self,key):
        values=server_values(self.config,key,'ackermann_pi')
        if values['launch_throttle'] is None:
            values['launch_throttle']=max(getattr(self,'virtual_throttle_limit',.22),.28)
        if values['min_gap'] is None:
            values['min_gap']=self.config.get('min_gap',.8)
        return values

    def prepare_agents(self, reset=False):
        self.agents, self.routes, self.route_index, self.trajectories = {}, {}, {}, {}
        self.corner_profiles = {}
        self.overtake_profiles, self.drive_started = {}, {}
        self.dynamic_overtake_ctx, self.dynamic_overtake_state, self.obs_speed_ema = {}, {}, {}
        self.launch_allowed = {}
        self.start_delay_notified = set()
        self.speed_hold_reasons = {}
        self.navigation_samples, self.track_widths, self.arrival_latched = {}, {}, set()
        self.planned_goals, self.planned_starts = {}, {}
        self.route_gears, self.route_cusps, self.route_segments, self.route_checkpoints = {}, {}, {}, {}
        self.route_checkpoint_tolerances = {}
        self.traffic_route_audits, self.actor_target_speeds, self.first_motion, self.launch_started = {}, {}, {}, {}
        self.speed_controllers, self.last_nav_time = {}, None
        self.effective_algorithms = {}
        self.intersection_decision = self.last_conflict_event = self.last_conflict_time = None
        _plan_t0 = time.monotonic()
        self.parked = {key for key, actor in self.actors.items() if actor.is_alive and not reset and actor_route_speed(self.config, self.specs[key]) <= 0.0}
        self.agents.update(dict.fromkeys(self.parked))
        moving = [(key, actor) for key, actor in self.actors.items() if actor.is_alive and key not in self.parked]
        if self.parked:
            event('跳过静止车辆规划：' + '、'.join(car_name(key) for key in self.actors if key in self.parked))
        for key in self.parked:
            self.effective_algorithms[car_name(key)]=dict(status='parked')
        if not moving:
            return
        from agents.navigation.basic_agent import BasicAgent
        from agents.navigation.local_planner import LocalPlanner, RoadOption
        try:
            from backend.kinematic_route import plan_on_map
        except ModuleNotFoundError:
            from kinematic_route import plan_on_map

        class TrajectoryTracker(LocalPlanner):
            def run_step(self, debug=False):
                tf = self._vehicle.get_transform()
                bx, by = body_center(self._vehicle, tf)
                lookahead = self._base_min_distance + 0.5 * velocity(self._vehicle)
                # Keep the final target until Worker verifies both pose and stop.
                while len(self._waypoints_queue) > 1:
                    waypoint, _ = self._waypoints_queue[0]
                    wloc = waypoint.transform.location
                    if math.hypot(wloc.x - bx, wloc.y - by) >= lookahead:
                        break
                    self._waypoints_queue.popleft()
                if not self._waypoints_queue:
                    return carla.VehicleControl(brake=1.0)
                self.target_waypoint, self.target_road_option = self._waypoints_queue[0]
                return self._vehicle_controller.run_step(self._target_speed, self.target_waypoint)

        class TrajectoryAgent:
            """最小化 agent：只驱动 TrajectoryTracker，跳过 BasicAgent 的路由图构建。"""

            def __init__(self, vehicle, pairs, target_speed, options):
                from collections import deque
                self._local_planner = TrajectoryTracker(vehicle, opt_dict=options)
                self._local_planner._waypoints_queue = deque(pairs)
                self._target_speed = float(target_speed)

            def set_target_speed(self, speed):
                self._target_speed = float(speed)

            def set_global_plan(self, pairs):
                from collections import deque
                self._local_planner._waypoints_queue = deque(pairs)

            def run_step(self):
                # LocalPlanner 自己也有一个 _target_speed，必须每步同步过去，
                # 否则所有车都会按默认 20 km/h 跑，忽略各自设定的目标速度。
                self._local_planner._target_speed = self._target_speed
                return self._local_planner.run_step()

        class ReferenceWaypoint:
            def __init__(self, base, x, y, yaw):
                self.base = base
                self.transform = carla.Transform(
                    carla.Location(x=x, y=y, z=base.transform.location.z), carla.Rotation(yaw=yaw))

            def __getattr__(self, name):
                return getattr(self.base, name)

        road_map = self.world.get_map()
        planning_surface,planning_revision=load_region(RUNTIME,road_map)
        import hashlib
        map_key = (hashlib.sha256(road_map.to_opendrive().encode()).digest(), planning_revision)
        cache = self.__dict__.setdefault('_global_legs', {})
        traffic_settings=load_rules(ROOT)
        self.virtual_throttle_limit=max(.05,min(.75,traffic_settings.get('conflict',{}).get('max_virtual_throttle',.22)))
        def plan_leg(key, actor, start, goal, single_goal, quick=True):
            check_cancelled()
            plan_started = time.monotonic()
            route_method = 'unknown'
            pass_phases = None
            spec = self.specs[key]
            planner=selection(self.config,key,'planning')
            plan=server_values(self.config,key,planner)
            smooth_budget=min(plan['smooth_budget'],.9 if math.hypot(goal[0]-start[0],goal[1]-start[1])>60 else .45) if quick else plan['smooth_budget']
            lane_budget=min(plan['lane_budget'],.65) if quick else plan['lane_budget']
            for name,default in LANE_RULES.items():
                if plan[name] is None:plan[name]=traffic_settings.get(name,default)
            actor_traffic_settings=dict(traffic_settings,**{name:plan[name] for name in LANE_RULES})
            model=server_values(self.config,key,'kinematic')
            tf = actor.get_transform()
            loc = carla.Location(x=start[0], y=start[1], z=tf.location.z)
            curvature_limit, yaw_rate_limit, max_speed_limit = self._effective_kinematic_limits(key)
            use_lane_route = uses_lane_centerline(self.config.get('mode'))
            physics = self.tune_steering(actor) if curvature_limit is None and (key == 'ego' or use_lane_route) else actor.get_physics_control()
            wheels = physics.wheels
            steering_curve = [(p.x, p.y) for p in physics.steering_curve[:8]]
            steer = max((wheel.max_steer_angle for wheel in wheels), default=0.0)
            direction = tf.get_forward_vector()
            right = tf.get_right_vector()
            axle = [((wheel.position.x / 100 - tf.location.x) * direction.x + (wheel.position.y / 100 - tf.location.y) * direction.y) for wheel in wheels]
            wheelbase = model['wheelbase'] if model['wheelbase'] is not None else max(axle)-min(axle) if axle else 0.
            lateral_positions = [((wheel.position.x / 100 - tf.location.x) * right.x + (wheel.position.y / 100 - tf.location.y) * right.y) for wheel in wheels]
            track_width = model['track_width'] if model['track_width'] is not None else max(lateral_positions)-min(lateral_positions)
            if not 0.5 <= wheelbase <= 12 or not 0 < steer < 90:
                raise ValueError(car_name(key) + ' 无法读取有效的轴距和前轮转角')
            if curvature_limit is not None:
                # The physical limit is a bicycle angle. CARLA limits the inner wheel.
                inner_limit = model['max_steer_deg'] if model['max_steer_deg'] is not None else min(55.,math.degrees(steering_for_curvature(curvature_limit,wheelbase,track_width)))
                self.tune_steering(actor,inner_limit)
                physics=actor.get_physics_control()
                steer = max(wheel.max_steer_angle for wheel in physics.wheels)
                steering_curve = [(p.x, p.y) for p in physics.steering_curve[:8]]
                curvature_limit=min(curvature_limit,curvature_for_steering(math.radians(steer),wheelbase,track_width)) if model['max_steer_deg'] is None else curvature_for_steering(math.radians(steer),wheelbase,track_width)
            target = carla.Location(x=goal[0], y=goal[1], z=loc.z)
            try:
                def locate_driving(x, y):
                    check_cancelled()
                    return road_map.get_waypoint(carla.Location(x=x, y=y, z=loc.z), project_to_road=False)

                bounds = actor.bounding_box.extent
                # Leave actuator authority for tracking; full-lock paths have
                # no nonzero speed at which the steering curve can follow them.
                planning_steer = min(43.0, steer - 2.0)
                if curvature_limit is not None:
                    # Budget 10% of the measured physical curvature range for tracking corrections.
                    map_scale = self.config.get('rcar2_map_scale', 15.5)
                    virtual_capacity = curvature_for_steering(math.radians(steer), wheelbase, track_width)
                    planning_curvature = math.floor(plan['curvature_reserve']*min(curvature_limit,virtual_capacity)*map_scale*100.)/(map_scale*100.)
                    planning_steer = math.degrees(math.atan(planning_curvature * wheelbase))
                center_x, center_y = body_center(actor, tf)
                rear_offset = (center_x-tf.location.x) * direction.x + (center_y-tf.location.y) * direction.y - min(axle)
                rear_offset = max(0.,min(wheelbase,rear_offset)) if model['rear_offset'] is None else model['rear_offset']
                if rear_offset>wheelbase:
                    raise ValueError('后轴至车身中心的距离不能超过轴距')
                if use_lane_route:
                    try:from backend.lane_route import corridor_straight_entry, straight_lane_entry, plan_lane_route, quintic_lane_change, quintic_parked_pass, resolve_lane_waypoint, smooth_centerline_turns, smooth_lane_turn
                    except ModuleNotFoundError:from lane_route import corridor_straight_entry, straight_lane_entry, plan_lane_route, quintic_lane_change, quintic_parked_pass, resolve_lane_waypoint, smooth_centerline_turns, smooth_lane_turn
                    base_wp = resolve_lane_waypoint(road_map, start, road_map.get_waypoint(loc))
                    rules=LaneRules(road_map,base_wp,actor_traffic_settings,start,goal)
                    roadmap = Roadmap(road_map, locate_driving, base_wp, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset,planning_surface=planning_surface,region_revision=planning_revision,traffic_rules=rules)
                    requested_start, requested_goal = start, goal
                    start, goal = roadmap.resolve_pose(start), roadmap.resolve_pose(goal, align_heading=True)
                    rules.start,rules.goal=start,goal
                    self.planned_starts[key] = dict(requested=list(requested_start), actual=list(start))
                    self.planned_goals[key] = dict(requested=list(requested_goal), actual=list(goal))
                    for name, requested, actual in (('起点', requested_start, start), ('终点', requested_goal, goal)):
                        shift = math.hypot(actual[0] - requested[0], actual[1] - requested[1])
                        heading_shift = abs(wrap(math.radians(actual[2] - requested[2]))) * 180. / math.pi
                        if shift > 1e-6 or heading_shift > .05:
                            event(car_name(key) + ' ' + name + '已贴合到完整车身可行驶位姿：位置调整 %.2f m，航向调整 %.1f°，实际位姿 (%.2f, %.2f, %.1f°)' % (shift, heading_shift, actual[0], actual[1], actual[2]), 'warning')
                    # Use the edited surface for both endpoint connectors and
                    # native lane turns, before considering a free-space route.
                    try:
                        def body_free(x,y,yaw):
                            check_cancelled()
                            return roadmap.exact(x,y,yaw) and rules.allows_heading(x,y,yaw)
                        opposing = False
                        closed_course = single_goal and bool(traffic_settings.get('closed_course_lane_change'))
                        def change_free(x, y, yaw):
                            check_cancelled()
                            return roadmap.exact(x, y, yaw)
                        planned_cruise_kmh = self.config['return_speed_kmh'] if reset else actor_route_speed(self.config, spec)
                        if actor.type_id == 'vehicle.haut.car':
                            planned_cruise_kmh = min(planned_cruise_kmh, 25.0)
                        dimensions = tuple(round(v, 4) for v in (wheelbase, rear_offset, planning_steer, bounds.x, bounds.y))
                        scripted = spec.get('role')=='obstacle' and single_goal and rules.is_bidirectional(*start[:2])
                        cache_key = (map_key, planner, tuple(round(v, 5) for v in start), tuple(goal), dimensions, closed_course, scripted, json.dumps([plan, actor_traffic_settings], sort_keys=True))
                        cached = cache.get(cache_key)
                        try:from backend import leg_cache
                        except ModuleNotFoundError:import leg_cache
                        try:from backend.island_route import island_link
                        except ModuleNotFoundError:from island_route import island_link
                        folder=leg_cache.bucket(RUNTIME,cache_key)
                        island=island_link(roadmap,start,goal) if planner=='hybrid_astar' and (not cached or cached[3]!='island_link') else None
                        centered = None
                        scripted_opposing_req = scripted and (not rules.allows_heading(*start) or not rules.allows_heading(*goal))
                        if not island and planner=='hybrid_astar' and not scripted_opposing_req and (not cached or cached[3]!='straight_lane_entry_v2'):
                            centered = straight_lane_entry(start,goal,wheelbase,planning_steer,2*bounds.y,2*bounds.x,rear_offset,locate_driving,body_free,rules)
                        if centered:
                            cached = (*centered,False,'straight_lane_entry_v2',goal)
                        elif island:
                            cached=None
                        elif not cached:
                            cached=leg_cache.reuse(folder,roadmap,start,goal)
                        parking=island
                        goal_lane=road_map.get_waypoint(target,project_to_road=False,lane_type=carla.LaneType.Any)
                        if not cached and not island and planner=='hybrid_astar' and (rules.reference(*goal[:2]) is None or (goal_lane and goal_lane.lane_type==carla.LaneType.Parking)):
                            try:
                                parking=leg_cache.parking_entry(roadmap,start,goal)
                            except ValueError:
                                parking=None
                        start_lane_wp = resolve_lane_waypoint(road_map, start, road_map.get_waypoint(carla.Location(x=start[0], y=start[1], z=loc.z)))
                        change = None
                        corridor_hit = False
                        if not cached and not parking and planner!='astar':
                            change = corridor_straight_entry(start, goal, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset, locate_driving, change_free if scripted else body_free, rules, scripted=scripted)
                            corridor_hit = bool(change)
                            if not change:
                                change = quintic_lane_change(locate_driving, start, goal, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset, change_free, rules, closed_course)
                        shaped = None if cached or parking or change or planner=='astar' else (
                            smooth_centerline_turns(road_map, locate_driving, start_lane_wp, start, goal, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset, body_free, rules,time_budget=smooth_budget)
                            or smooth_lane_turn(locate_driving, start, goal, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset, body_free, rules)
                        )
                        if cached:
                            samples, rear_samples, opposing, route_method, goal = cached
                            rules.goal = goal
                            self.planned_goals[key]['actual'] = list(goal)
                        elif parking:
                            samples,rear_samples=parking
                            route_method='island_link' if island else 'reverse_parking'
                        elif change:
                            samples, rear_samples, opposing = change
                            route_method = 'scripted_straight' if (opposing and scripted and corridor_hit) else 'closed_course_quintic_lane_change' if opposing else ('corridor_straight' if corridor_hit else 'quintic_lane_change')
                        elif shaped:
                            samples, rear_samples = shaped
                            route_method = 'smooth_lane_turn'
                        elif planner=='hybrid_astar' and rules.reference(*start[:2]) is None and rules.reference(*goal[:2]) is None and math.hypot(goal[0]-start[0],goal[1]-start[1])<12.:
                            samples,rear_samples=roadmap.plan(start,goal,time_budget=min(8.,plan['roadmap_budget']))
                            route_method='local_unmarked_hybrid'
                        else:
                            samples, rear_samples = plan_lane_route(road_map, locate_driving, start_lane_wp, start, goal, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset, time_budget=lane_budget,body_free=body_free,lane_rules=rules,planner=planner)
                            route_method='astar_lane_network' if planner=='astar' else 'lane_centerline'
                        if planning_surface is not None:
                            validate_swept_region(samples,planning_surface,2*bounds.y,2*bounds.x)
                        if not opposing:
                            rules.validate(samples)
                    except ValueError:
                        if planner=='astar':
                            if quick and lane_budget<plan['lane_budget']:
                                return plan_leg(key,actor,requested_start,requested_goal,single_goal,False)
                            raise
                        pass_phases = None
                        opposing = False
                        aligned = None
                        scripted_opposing = scripted and (not rules.allows_heading(*start) or not rules.allows_heading(*goal))
                        if scripted_opposing:
                            free_roadmap = Roadmap(road_map, locate_driving, base_wp, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset, planning_surface=planning_surface, region_revision=planning_revision, traffic_rules=None)
                            samples, rear_samples = free_roadmap.plan(start, goal, time_budget=min(8.0, plan['roadmap_budget']))
                            opposing = True
                            route_method = 'scripted_opposing_roadmap'
                        elif quick and (lane_budget<plan['lane_budget'] or smooth_budget<plan['smooth_budget']):
                            return plan_leg(key,actor,requested_start,requested_goal,single_goal,False)
                        else:
                            if curvature_limit is not None:
                                goal_wp_probe = road_map.get_waypoint(carla.Location(x=goal[0], y=goal[1], z=loc.z))
                                up_list = goal_wp_probe.previous(6.0) if goal_wp_probe else []
                                up_delta = wrap(math.radians((up_list[0].transform.rotation.yaw if up_list else 0.0) - goal[2])) if up_list else 0.0
                                if abs(up_delta) >= math.radians(1.5):
                                    yaw_offsets = (6.0, 12.0, 16.0, -6.0, -12.0, -16.0) if up_delta >= 0.0 else (-6.0, -12.0, -16.0, 6.0, 12.0, 16.0)
                                    for delta_deg in yaw_offsets:
                                        check_cancelled()
                                        cand_yaw = (goal[2] + delta_deg + 180.0) % 360.0 - 180.0
                                        cand_goal = (goal[0], goal[1], cand_yaw)
                                        if not body_free(*cand_goal):
                                            continue
                                        prev_goal = rules.goal
                                        rules.goal = cand_goal
                                        try:
                                            cand = smooth_centerline_turns(road_map, locate_driving, start_lane_wp, start, cand_goal, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset, body_free, rules, time_budget=0.45)
                                            if cand:
                                                c_samples, c_rear = cand
                                                if planning_surface is not None:
                                                    validate_swept_region(c_samples, planning_surface, 2 * bounds.y, 2 * bounds.x)
                                                rules.validate(c_samples)
                                                aligned = (c_samples, c_rear, cand_goal, delta_deg)
                                                break
                                        except ValueError:
                                            pass
                                        rules.goal = prev_goal
                            if aligned:
                                samples, rear_samples, goal, delta_deg = aligned
                                rules.goal = goal
                                self.planned_goals[key]['actual'] = list(goal)
                                route_method = 'smooth_lane_turn'
                                event(car_name(key) + ' 弯道终点航向超出物理最小转弯半径，已保持终点坐标不变并微调航向 %+.1f°（实际 %.1f°）以采用平滑车道规划' % (delta_deg, goal[2]), 'warning')
                            else:
                                wider_turn = roadmap.forward_turn(start,goal,time_budget=min(6.0, plan['wide_turn_budget'])) if curvature_limit is not None else None
                                if wider_turn:
                                    samples, rear_samples = wider_turn
                                    route_method='directed_wider_turn'
                                else:
                                    rm_budget = min(8.0, plan['roadmap_budget'])
                                    try:
                                        samples,rear_samples=roadmap.plan(start,goal,time_budget=rm_budget)
                                    except ValueError:
                                        lane=road_map.get_waypoint(carla.Location(x=goal[0],y=goal[1],z=loc.z))
                                        solved_mid = None
                                        for back_d in (7., 13.):
                                            upstream = lane.previous(back_d) if lane else []
                                            if not upstream:
                                                continue
                                            tf_mid = upstream[0].transform
                                            mid = (tf_mid.location.x, tf_mid.location.y, tf_mid.rotation.yaw)
                                            if not roadmap.exact(*mid):
                                                continue
                                            check_cancelled()
                                            try:
                                                sub_b = min(5.0, max(3.0, plan['roadmap_budget'] / 3.))
                                                first,first_rear=roadmap.plan(start,mid,time_budget=sub_b)
                                                last,last_rear=roadmap.plan(mid,goal,time_budget=sub_b)
                                                solved_mid = (first[:-1]+last, first_rear[:-1]+last_rear)
                                                break
                                            except ValueError:
                                                continue
                                        if not solved_mid:
                                            raise
                                        samples,rear_samples=solved_mid
                                    route_method='directed_roadmap_hybrid'
                    audit = rules.analyze(samples) if opposing else rules.validate(samples)
                    self.traffic_route_audits[key] = dict(audit, method=route_method)
                    if route_method=='scripted_straight':
                        event(car_name(key)+' 按虚拟场景指定航向直行进入对向车道')
                    elif opposing:
                        event(car_name(key) + ' 已采用封闭场地五次多项式换道')
                    local=selection(self.config,key,'local')
                    if local=='realtime_lane' and not reset:
                        self.dynamic_overtake_ctx[key] = dict(
                            road_map=road_map, locate_driving=locate_driving,
                            planning_surface=planning_surface, traffic_settings=actor_traffic_settings,
                            rules=rules, roadmap=roadmap, goal=goal,
                            wheelbase=wheelbase, planning_steer=planning_steer,
                            width=2 * bounds.y, length=2 * bounds.x, rear_offset=rear_offset,
                            track_width=track_width, steer=steer, steering_curve=steering_curve,
                            curvature_limit=curvature_limit,
                            cruise_kmh=planned_cruise_kmh,
                            closed_course=bool(traffic_settings.get('closed_course_lane_change')),
                            parameters=server_values(self.config,key,local),
                            ReferenceWaypoint=ReferenceWaypoint, RoadOption=RoadOption,
                        )
                    event(car_name(key)+' 已采用车道方向优先规划，非交叉口变道 %d 次' % self.traffic_route_audits[key]['lane_changes'])
                elif key == 'ego':
                    try:
                        from backend.kinematic_route import _seam_aware_locator
                    except ModuleNotFoundError:
                        from kinematic_route import _seam_aware_locator
                    requested_goal = goal
                    goal = resolve_goal(_seam_aware_locator(road_map, locate_driving, road_map.get_waypoint(loc)), goal, 2 * bounds.y, 2 * bounds.x, road_map.get_waypoint(target))
                    self.planned_goals[key] = dict(requested=list(requested_goal), actual=list(goal))
                    if math.hypot(goal[0] - requested_goal[0], goal[1] - requested_goal[1]) > 1e-6:
                        event(car_name(key) + ' 终点车身贴边，已向道路内侧微调 %.2f m（地图单位），实际终点 (%.2f, %.2f, %.1f°)' % (math.hypot(goal[0] - requested_goal[0], goal[1] - requested_goal[1]), goal[0], goal[1], goal[2]), 'warning')
                    samples, rear_samples = plan_body_route(road_map, locate_driving, road_map.get_waypoint(loc), start, goal, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset)
                else:
                    safe_steer = math.degrees(math.atan(.98 * math.tan(math.radians(min(steer, 32.0)))))
                    samples = plan_on_map(road_map, locate_driving, road_map.get_waypoint(loc), road_map.get_waypoint(target), start, goal, wheelbase, safe_steer, 2 * bounds.y, 2 * bounds.x, planner=planner)
                    rear_samples, rear_offset = samples, 0.0
                if planning_surface is not None:
                    validate_swept_region(samples,planning_surface,2*bounds.y,2*bounds.x)
                if use_lane_route:
                    if len(cache) >= 48:
                        cache.pop(next(iter(cache)))
                    cache[cache_key] = samples, rear_samples, opposing, route_method, goal
                    if not opposing and (centered or not cached or route_method=='cached_splice'):
                        leg_cache.store(folder,start,goal,rear_samples)
                    if cached and not centered:
                        event(car_name(key)+' 全局路段缓存命中：'+route_method)
            except ValueError as error:
                raise ValueError(str(error)) from error
            try:
                with open('/tmp/plan_detail.txt', 'a') as log:
                    log.write('%s 方式=%s 耗时=%.2fs 轴距=%.2f 后轴偏移=%.3f 规划转角=%.2f 物理转角=%.1f 车身=%.2fx%.2f\n' % (key, route_method, time.monotonic()-plan_started, wheelbase, rear_offset, planning_steer, steer, 2*bounds.x, 2*bounds.y))
            except OSError:
                pass
            self.effective_algorithms[car_name(key)]={
                'model':dict(algorithm='kinematic',values=dict(model,wheelbase=wheelbase,track_width=track_width,rear_offset=rear_offset,max_steer_deg=steer),geometry=dict(length=2*bounds.x,width=2*bounds.y,curvature_limit=curvature_limit,planning_steer=planning_steer)),
                'planning':dict(algorithm=planner,values=dict(plan,arrival_distance=self.actor_parameter(key,'planning','arrival_distance')),method=route_method),
                'local':dict(algorithm=selection(self.config,key,'local'),values=server_values(self.config,key,selection(self.config,key,'local'))),
                'virtual_control':dict(algorithm='ackermann_pi',values=self.virtual_parameters(key)),
            }
            return samples, rear_samples, (wheelbase, steer, steering_curve, track_width, curvature_limit, yaw_rate_limit, max_speed_limit), pass_phases

        for key, actor in moving:
            spec = self.specs[key]
            tf = actor.get_transform()
            start = (*body_center(actor, tf), tf.rotation.yaw)
            if self.config.get('mode') == 'synchronized':
                start = spec['x'], spec['y'], spec['yaw']
            if reset:
                goals = [(spec['x'], spec['y'], spec['yaw'])]
            elif 'goals' in spec:
                goals = [(point['x'], point['y'], point['yaw']) for point in spec['goals']]
            else:
                goals = [(spec['goal_x'], spec['goal_y'], spec.get('goal_yaw', 90))]
            samples, directions, checkpoints, pass_profile_phases = [], [], [], []
            first_start = None
            for number, goal in enumerate(goals, 1):
                if math.hypot(start[0]-goal[0], start[1]-goal[1]) < 1e-5 and abs(wrap(math.radians(start[2]-goal[2]))) < 1e-5:
                    continue
                if len(goals) == 1 and math.hypot(start[0]-goal[0], start[1]-goal[1]) < self.actor_parameter(key,'planning','arrival_distance') and abs(wrap(math.radians(start[2]-goal[2]))) < math.radians(10):
                    break
                try:
                    leg, rear_leg, geometry, pass_phases = plan_leg(key, actor, start, goal, len(goals) == 1)
                    if not leg or len(leg) != len(rear_leg):
                        raise ValueError('规划未返回有效轨迹')
                    if samples:
                        if math.hypot(start[0]-leg[0][0], start[1]-leg[0][1]) > .02 or abs(wrap(math.radians(start[2]-leg[0][2]))) > math.radians(1.0):
                            raise ValueError('相邻轨迹段的连接位姿不一致')
                        checkpoints.append(len(samples) - 1)
                        samples.pop()
                        directions.pop()
                    else:
                        first_start = self.planned_starts.get(key)
                    phase_offset = len(samples)
                    if pass_phases:
                        pass_profile_phases.append(tuple(phase_offset + point for point in pass_phases))
                    samples.extend(leg)
                    directions.extend(gears(rear_leg))
                    start = tuple(leg[-1][:3])
                    self.planned_goals[key] = dict(requested=list(goal), actual=list(start))
                except ValueError as error:
                    raise ValueError('%s 目标点 %d：%s' % (car_name(key), number, error)) from error
            if not samples:
                self.agents[key] = None
                continue
            if first_start:
                self.planned_starts[key] = first_start
            self.route_checkpoints[key] = deque(checkpoints)
            wheelbase, steer, steering_curve, track_width, curvature_limit, yaw_rate_limit, max_speed_limit = geometry
            speed = self.config['return_speed_kmh'] if reset else actor_route_speed(self.config, spec)
            if actor.type_id == 'vehicle.haut.car':
                speed = min(speed, 25.0)
            options = {'base_min_distance': 0.4, 'max_steering': 1.0, 'max_brake': 1.0, 'ignore_vehicles': True, 'dt': self.config.get('dt', .05)}
            pairs = [(ReferenceWaypoint(wp, x, y, yaw), RoadOption.LANEFOLLOW)
                     for x, y, yaw, _, wp in samples]
            # 不再构造 BasicAgent：它会为整张地图建一次 GlobalRoutePlanner 路由图，
            # 而这份路由图随后就被替换掉，纯属白算十几秒。
            # 这里只保留本项目实际使用的 TrajectoryTracker。
            agent = TrajectoryAgent(actor, pairs, speed, options)
            self.agents[key] = agent
            self.routes[key] = [(row[0], row[1]) for row in samples]
            self.navigation_samples[key] = samples
            self.track_widths[key] = track_width
            self.route_gears[key] = directions
            self.route_cusps[key] = [index for index in range(1, len(directions)) if directions[index] != directions[index - 1]] + [len(directions) - 1]
            self.route_segments[key] = 0
            self.trajectories[key] = speed, [row[3] for row in samples], wheelbase, steer, steering_curve
            if pass_profile_phases:
                scale = self.config.get('rcar2_map_scale', 15.5)
                profiles=[overtake_speed_profile(samples, phases, speed, scale, max_speed_limit, yaw_rate_limit, wheelbase, steer, steering_curve, track_width if curvature_limit is not None else 0.0) for phases in pass_profile_phases]
                self.overtake_profiles[key]=(profiles[0][0],[max(profile[1][index] for profile in profiles) for index in range(len(samples))])
                self.actor_target_speeds[key] = 0.
                peak = max(value for _, values in profiles for value in values) / (3.6 * scale)
                event(car_name(key) + ' 超车速度规划：巡航 %.2f → 借道 %.2f m/s' % (speed / (3.6 * scale), peak))
            elif curvature_limit is not None:
                _, _, max_spd_lim = self._effective_kinematic_limits(key)
                s_boost = 1.5 if spec.get('role') == 'ego' else 1.0
                self.corner_profiles[key]=synchronized_corner_profile(samples,speed,curvature_limit,self.config.get('rcar2_map_scale',15.5),self.virtual_parameters(key)['tight_turn_speed'],straight_boost=s_boost,max_speed_phy=max_spd_lim)
            self.route_index[key] = 0
        # Each vehicle starts only after its configured start_delay_s; do not
        # add cross-vehicle reservations that can hold a vehicle past that time.
        self.intersection_decision=None
        # Apply start corrections only after all routes pass geometric validation.
        for key, planned in self.planned_starts.items():
            actor = self.actors[key]
            tf = actor.get_transform()
            if self.config.get('mode') == 'synchronized':
                # Preserve the measured pose; never teleport a physical twin to a corrected heading.
                set_body_center(actor,tf,*planned['requested'])
            elif math.hypot(planned['actual'][0]-planned['requested'][0],planned['actual'][1]-planned['requested'][1]) > 1e-6:
                set_body_center(actor,tf,*planned['actual'][:2],tf.rotation.yaw)
        try:
            event('轨迹规划完成，共 %d 台车，耗时 %.1f 秒' % (len(self.routes), time.monotonic()-_plan_t0))
        except Exception:
            pass

    def start(self,config,actors):
        self.require_world()
        if config.get('mode') not in ('virtual','synchronized'):raise ValueError('此任务需要虚拟车或虚实同步模式')
        if config.get('algorithm')!='navigation':raise ValueError('旧独立虚拟模型已废除，请使用 CARLA 路线导航')
        if self.status in ['running','resetting','stopping','manual','preparing']:raise ValueError('已有任务或驾驶控制正在运行')
        check_cancelled()
        self.config=config
        for sp in actors:
            if sp['id'] in self.specs:self.specs[sp['id']]=sp
        existing = {key for key, actor in self.actors.items() if actor.is_alive}
        requested = {spec['id'] for spec in actors}
        if config.get('mode') == 'synchronized' and existing != requested:
            self.rebuild(config, actors)
            for _ in range(8):self.world.wait_for_tick(2.)
        elif not existing:
            for spec in actors:self.spawn(spec)
            for _ in range(8):self.world.wait_for_tick(2.)
        _t0=time.monotonic()
        check_cancelled()
        if config.get('mode') == 'synchronized':
            for key, actor in self.actors.items():
                spec = self.specs[key]
                if actor.is_alive and actor_route_speed(config, spec) <= 0.0:
                    actor.apply_control(carla.VehicleControl(brake=1.))
                    set_body_center(actor, actor.get_transform(), spec['x'], spec['y'], spec['yaw'])
        self.prepare_agents(False);_t1=time.monotonic()
        check_cancelled()
        self.claim();_t2=time.monotonic()
        check_cancelled()
        self.trace={};self.replay={};self.replay_i={};self.replay_best={};self.replay_stuck={};self.run_start_poses={};self.run_start_transforms={}
        for _k,_a in self.actors.items():
            if _a.is_alive:
                _tf = _a.get_transform()
                _pose = (*body_center(_a, _tf), _tf.rotation.yaw)
                self.trace[_k]=[_pose];self.run_start_poses[_k]=_pose;self.run_start_transforms[_k]=_tf
        self.collisions=deque(maxlen=256);self.epoch=self.world.get_snapshot().timestamp.elapsed_seconds
        try:
            open('/tmp/start_timing.txt','a').write('规划 %.2f 秒 / 时钟 %.2f 秒 / 合计 %.2f 秒\n' % (_t1-_t0,_t2-_t1,time.monotonic()-_t0))
        except Exception:pass
        event('启动耗时分解：规划 %.1f 秒 / 时钟 %.1f 秒' % (_t1-_t0,_t2-_t1))
        self.sync_held = bool(config.get('sync_start_held'))
        if self.sync_held:
            self.brake_all()
        self.status='running';event('CARLA 虚拟车路线导航已启动');return dict(status=self.status,effective_algorithms=self.effective_algorithms)
    def reset(self,config,actors):
        self.require_world()
        if config.get('mode') not in ('virtual','synchronized'):raise ValueError('此任务需要虚拟车或虚实同步模式')
        if self.status in ['running','preparing','stopping','manual']:raise ValueError('请先停止运行再归位')
        self.config=config
        for sp in actors:
            if sp['id'] in self.specs:self.specs[sp['id']]=sp
        if not self.actors:raise ValueError('尚未生成车辆，无法导航归位')
        self.claim()
        trace=self.__dict__.get('trace',{})
        self.replay={k:list(reversed(v)) for k,v in trace.items() if v}
        for key,actor in self.actors.items():
            if key in self.replay or not actor.is_alive:continue
            spec=self.specs.get(key) or {}
            if 'x' not in spec or 'y' not in spec:continue
            tf=actor.get_transform()
            target=self.run_start_poses.get(key,(spec['x'],spec['y'],spec.get('yaw',tf.rotation.yaw)))
            cx, cy = body_center(actor, tf)
            distance = math.hypot(target[0] - cx, target[1] - cy)
            count=max(2,int(distance/0.3))
            yaw_delta=math.degrees(wrap(math.radians(target[2]-tf.rotation.yaw)))
            self.replay[key]=[(cx+(target[0]-cx)*i/count,
                               cy+(target[1]-cy)*i/count,
                               tf.rotation.yaw+yaw_delta*i/count) for i in range(count+1)]
        self.trace={}
        self.replay_i={key:0 for key in self.replay};self.replay_stuck={};self.replay_best={}
        event('复位：按记录轨迹倒序回放并校准起点位置与航向，共 %d 台车' % len(self.replay))
        self.sync_held = False
        self.status='resetting';self.epoch=self.world.get_snapshot().timestamp.elapsed_seconds
        return dict(status=self.status)
    def sync_hold(self, hold):
        if self.config.get('mode') != 'synchronized' or self.status not in ('running','resetting','completed','ready'):
            return dict(held=False,resumed=False)
        if hold:
            self.brake_all()
        elif self.sync_held and self.status == 'running' and not self.__dict__.get('drive_started'):
            self.epoch = self.world.get_snapshot().timestamp.elapsed_seconds
        self.sync_held = bool(hold)
        return dict(held=self.sync_held,resumed=not self.sync_held)
    def request_stop(self):
        self.sync_held = False
        if self.owns_clock:self.status='stopping';self.brake_steps=0
        else:self.status='stopped';self.brake_all()
        return dict(status=self.status)
    def brake_all(self):
        for a in self.actors.values():
            if a.is_alive:a.apply_control(carla.VehicleControl(brake=1.))
        self.control.update(throttle=0.,brake=1.,steer=0.)
    def maybe_plan_dynamic_overtake(self, key, actor, cx, cy, yaw_deg, cur_speed_mps, elapsed):
        """Plan and continuously update a compact speed-adaptive overtaking trajectory in real time."""
        ctx = self.__dict__.get('dynamic_overtake_ctx', {}).get(key)
        if not ctx:
            return
        local=ctx.get('parameters') or server_values(self.config,key,'realtime_lane')
        interval=local['check_interval']
        drive_start = self.drive_started.setdefault(key, elapsed)
        drive_age = elapsed - drive_start
        # Continuously smooth real-time speeds of ego and all other vehicles.
        ema_map = self.__dict__.setdefault('obs_speed_ema', {})
        for other_key, other_actor in self.actors.items():
            if not other_actor.is_alive:
                continue
            v_now = velocity(other_actor)
            prev = ema_map.get(other_key)
            ema_map[other_key] = v_now if prev is None else (0.70 * prev + 0.30 * v_now)
        state = self.__dict__.setdefault('dynamic_overtake_state', {}).setdefault(key, {})
        active_index=self.route_index[key]
        current_rows=self.navigation_samples[key]
        if state.get('active') and state.get('kind')=='pass':
            own_now=pose(actor)
            axis=complex(math.cos(own_now['yaw']),math.sin(own_now['yaw']))
            urgent=any(other_key not in (key,state['obs_key']) and other.is_alive and oncoming_threat(own_now,pose(other),axis,local['oncoming_range'],local['oncoming_ttc']) is not None for other_key,other in self.actors.items())
            if urgent:
                state['plan_generation']=state.get('plan_generation',0)+1
                state.update(active=False,planning=False,last_check=elapsed-interval)
                state.pop('pending_result',None)
                self.overtake_profiles.pop(key,None)
        if state.get('active'):
            if active_index>=state['join_index']-1:
                state.clear()
                self.overtake_profiles.pop(key,None)
            elif state['kind'] in ('oncoming','parked'):
                if elapsed>=state.get('next_clearance_check',0.):
                    state['next_clearance_check']=elapsed+interval
                    state['blocked']=not predicted_clearance(current_rows[active_index:state['join_index']+1],self.maneuver_traffic(actor),ctx['width'],ctx['length'],max(.65,cur_speed_mps),2.)
                return
        # Apply completed async dynamic overtake plan/replan on the main control tick (zero tick blocking).
        pending = state.pop('pending_result', None)
        if pending is not None and pending[0] is None and pending[1].get('kind')=='oncoming':
            failed_key=pending[1].get('obs_key')
            if state.get('oncoming_failure_logged')!=failed_key:
                event(car_name(key)+' 未找到安全的迎面变道轨迹，尝试静止障碍绕行 · '+car_name(failed_key),'warning')
                state['oncoming_failure_logged']=failed_key
            state['skip_oncoming_until']=elapsed+.6
            state['last_check']=elapsed-interval
            pending=None
        if pending is not None:
            chosen, meta = pending
            is_replan = bool(meta.get('is_replan'))
            if meta.get('kind') in ('oncoming','parked') and not chosen:
                state['last_check']=elapsed+.15
                return
            if chosen and 'anchor' in meta:
                centers, rear_samples, opposing, phases, used_boost = chosen
                anchor=meta['anchor']
                parked=meta['kind']=='parked'
                match=max(0,active_index-meta['origin_index']) if parked else 0
                prefix_end = min(len(centers), max(match + 1, 30))
                prefix_dist = min(math.hypot(centers[i][0]-cx, centers[i][1]-cy) for i in range(match, prefix_end))
                if active_index>=anchor or (parked and active_index>meta['departure']) or prefix_dist>1.5:
                    return
                obstacle=self.actors.get(meta['obs_key'])
                if not obstacle or not obstacle.is_alive:
                    return
                directions=rear_samples if parked else gears(rear_samples)
                tolerance=meta['lane_width']+.35 if meta['kind']=='oncoming' else .02
                try:
                    combined,combined_gears,checkpoints=join_detour(centers,directions,current_rows,self.route_gears[key],self.route_checkpoints[key],anchor,tolerance)
                except ValueError:
                    return
                nearest=match if parked else min(range(min(len(centers),25)),key=lambda i:math.hypot(centers[i][0]-cx,centers[i][1]-cy))
                live_traffic=self.maneuver_traffic(actor,meta['obs_key'] if meta['kind']=='pass' else None)
                clearance_speed=max(cur_speed_mps,.65,meta['v_pass_phy']*meta['scale'] if meta['kind']=='pass' else 0.)
                clr_end = min(len(centers), phases[3] + 6) if (meta['kind'] == 'pass' and phases) else len(centers)
                if not predicted_clearance(centers[nearest:clr_end],live_traffic,ctx['width'],ctx['length'],clearance_speed,math.inf if parked else 2.5):
                    return
                self.agents[key].set_global_plan([(ctx['ReferenceWaypoint'](wp,x,y,yaw),ctx['RoadOption'].LANEFOLLOW) for x,y,yaw,_,wp in combined[nearest:]])
                self.routes[key]=[(row[0],row[1]) for row in combined]
                self.navigation_samples[key]=combined
                self.route_gears[key]=combined_gears
                self.route_checkpoints[key]=deque(checkpoints)
                self.route_cusps[key]=[i for i in range(1,len(combined_gears)) if combined_gears[i]!=combined_gears[i-1]]+[len(combined_gears)-1]
                self.route_segments[key],self.route_index[key]=0,nearest
                self.trajectories[key]=ctx['cruise_kmh'],[row[3] for row in combined],ctx['wheelbase'],ctx['steer'],ctx['steering_curve']
                self.route_checkpoint_tolerances[key]={}
                if ctx['curvature_limit']:
                    s_boost = 1.5 if self.specs.get(key, {}).get('role') == 'ego' else 1.0
                    self.corner_profiles[key]=synchronized_corner_profile(combined,ctx['cruise_kmh'],ctx['curvature_limit'],meta['scale'],self.virtual_parameters(key)['tight_turn_speed'],straight_boost=s_boost,max_speed_phy=meta.get('max_speed'))
                if meta['kind'] in ('pass','parked') or phases:
                    profile_rows=combined
                    profile_phases=meta.get('phases') if meta['kind']=='parked' else phases
                    obs_speed=meta.get('v_obs_map',0.)
                    self.overtake_profiles[key]=overtake_speed_profile(profile_rows,profile_phases,ctx['cruise_kmh'],meta['scale'],meta['max_speed'],meta['yaw_rate'],ctx['wheelbase'],ctx['steer'],ctx['steering_curve'],ctx['track_width'],obstacle_speed_mps=obs_speed,initial_speed_mps=cur_speed_mps,boost_approach=used_boost)
                    self.drive_started[key]=elapsed-1.
                    peak = max(self.overtake_profiles[key][1]) / (3.6 * meta['scale'])
                    event(car_name(key) + ' 借道超车速度曲线：巡航 %.2f → 借道 %.2f m/s' % (ctx['cruise_kmh'] / (3.6 * meta['scale']), peak))
                avoid_speed=None if phases else meta.get('avoid_speed')
                state.update(active=True,opening_gap=False,join_index=len(centers)-1,obs_key=meta['obs_key'],kind=meta['kind'],avoid_speed=avoid_speed,blocked=False,phases=phases,last_replan_t=elapsed)
                kind={'oncoming':'左变道避让迎面车辆','parked':'左变道绕行静止车辆','pass':'动态借道超车'}[meta['kind']]
                if is_replan:kind='更新超车回归轨迹'
                event(car_name(key)+' 实时规划'+kind+' · '+car_name(meta['obs_key']))
                return
            if is_replan:
                state['last_check'] = elapsed + 0.20
            else:
                state['opening_gap'] = False
                state['last_check'] = elapsed + 0.25
            return
        if state.get('planning'):
            return
        # Online continuous monitoring & replanning while an overtake is actively in progress.
        if state.get('active'):
            if elapsed-state.get('last_check',-999.)<interval:
                return
            state['last_check'] = elapsed
            obs_key = state.get('obs_key')
            obs_actor = self.actors.get(obs_key) if obs_key else None
            if obs_actor is None or not obs_actor.is_alive:
                return
            rules = ctx['rules']
            obs = pose(obs_actor)
            obs_ref = rules.reference(obs['x'], obs['y'])
            if obs_ref is None:
                return
            heading_deg = obs_ref['yaw']
            heading_rad = math.radians(heading_deg)
            hx, hy = math.cos(heading_rad), math.sin(heading_rad)
            orig_wp = obs_ref['waypoint']
            adj_wp = orig_wp.get_left_lane()
            if adj_wp is None:
                return
            ox_ref, oy_ref = orig_wp.transform.location.x, orig_wp.transform.location.y
            lane_offset = -(adj_wp.transform.location.x - ox_ref) * hy + (adj_wp.transform.location.y - oy_ref) * hx
            ego_rx = cx - ctx['rear_offset'] * math.cos(math.radians(yaw_deg))
            ego_ry = cy - ctx['rear_offset'] * math.sin(math.radians(yaw_deg))
            s_ego = (ego_rx - ox_ref) * hx + (ego_ry - oy_ref) * hy
            y_ego = -(ego_rx - ox_ref) * hy + (ego_ry - oy_ref) * hx
            obs_buf = body_polygon(obs['x'], obs['y'], math.degrees(obs['yaw']), obs['width'], obs['length']).buffer(0.60)
            obs_stations = [((px - ox_ref) * hx + (py - oy_ref) * hy) - ctx['rear_offset'] for px, py in obs_buf.exterior.coords]
            obs_front = max(obs_stations)
            yaw_diff = abs(((yaw_deg - heading_deg + 180.0) % 360.0) - 180.0)
            if s_ego > obs_front + 0.5 and abs(y_ego) < 0.22 * abs(lane_offset) and yaw_diff < 12.0:
                return
            centers = current_rows[:state['join_index']+1]
            current_idx = self.route_index.get(key, 0)
            phases = state.get('phases') or (0, 0, 0, len(centers) - 1)
            if current_idx >= len(centers) - 3:
                return
            state['blocked']=not predicted_clearance(centers[current_idx:],self.maneuver_traffic(actor,obs_key),ctx['width'],ctx['length'],max(.65,cur_speed_mps),2.)
            # Estimate live obstacle speed and actual observed ego speed.
            v_obs_inst = max(0.0, obs['v'] * math.cos(obs['yaw'] - heading_rad))
            v_obs_ema = max(0.0, ema_map.get(obs_key, obs['v']) * math.cos(obs['yaw'] - heading_rad))
            v_obs_now = max(v_obs_inst, v_obs_ema)
            scale = self.config.get('rcar2_map_scale', 15.5)
            v_obs_phy = v_obs_now / scale
            _, yaw_rate, max_speed = self._effective_kinematic_limits(key)
            cruise_phy = min(max_speed, ctx['cruise_kmh'] / (3.6 * scale))
            v_pass_phy = adaptive_overtake_speed(cruise_phy, v_obs_phy, max_speed)
            v_pass_map = v_pass_phy * scale
            v_ego_ema = ema_map.get(key, cur_speed_mps)
            v_ego_actual = max(0.35 * v_pass_map, min(v_pass_map, min(v_ego_ema, cur_speed_mps) if cur_speed_mps > 0.2 else v_ego_ema))
            try:
                from backend.lane_route import dynamic_path_clear, quintic_return_replan
            except ModuleNotFoundError:
                from lane_route import dynamic_path_clear, quintic_return_replan
            obs_axis = complex(hx, hy)
            # Only replan return once ego is pulling out or in the opposing lane (avoid thrashing before pull-out).
            in_overtake = (abs(y_ego) > 0.55) or (current_idx >= max(0, phases[0] + 3))
            if not in_overtake:
                return
            path_safe = dynamic_path_clear(
                centers, obs_buf, v_obs_now, obs_axis,
                ctx['width'], ctx['length'], v_ego_actual,
                start_index=current_idx, time_unc=0.25,
            )
            # Compute current planned return_start station in this frame.
            ret_idx = min(len(centers) - 1, phases[2])
            ret_row = centers[ret_idx]
            ret_rx = ret_row[0] - ctx['rear_offset'] * math.cos(math.radians(ret_row[2]))
            ret_ry = ret_row[1] - ctx['rear_offset'] * math.sin(math.radians(ret_row[2]))
            cur_return_s = (ret_rx - ox_ref) * hx + (ret_ry - oy_ref) * hy
            state['return_start_s'] = cur_return_s
            # Also check if ego is stabilized in opposing lane well ahead of obstacle and can return earlier.
            in_opp_straight = abs(y_ego - lane_offset) < 0.75 and yaw_diff < 8.0
            can_return_earlier = (
                path_safe
                and in_opp_straight
                and (elapsed - state.get('last_replan_t', -999.0) >= 0.8)
                and s_ego > obs_front + 0.4
                and cur_return_s > s_ego + 2.4
            )
            if path_safe and not can_return_earlier:
                return
            replan_reason = 'early' if (path_safe and can_return_earlier) else 'safety'
            splice_idx = min(len(centers) - 1, current_idx + 4)
            splice_pose = (centers[splice_idx][0], centers[splice_idx][1], centers[splice_idx][2])
            roadmap = ctx['roadmap']
            goal = centers[-1][:3]
            local_rules=LaneRules(ctx['road_map'],orig_wp,ctx['traffic_settings'],splice_pose,goal)
            traffic=self.maneuver_traffic(actor,obs_key)
            meta = dict(
                obs_key=obs_key, v_obs_map=v_obs_now, v_obs_phy=v_obs_phy, v_pass_phy=v_pass_phy,
                scale=scale, max_speed=max_speed, yaw_rate=yaw_rate, along=0.0,
                is_replan=True, replan_reason=replan_reason,anchor=state['join_index'],kind='pass',
            )
            generation=state.get('plan_generation',0)+1
            state['plan_generation']=generation
            state['planning'] = True

            def _replan_worker():
                try:
                    def dynamic_free(x, y, yaw):
                        return roadmap.exact(x, y, yaw)
                    res = quintic_return_replan(
                        ctx['locate_driving'], splice_pose, goal,
                        ctx['wheelbase'], ctx['planning_steer'],
                        ctx['width'], ctx['length'], ctx['rear_offset'],
                        dynamic_free, local_rules, obs, obs_buf, v_obs_now, True,
                        pass_speed=v_pass_map, actual_ego_speed=v_ego_actual,
                        curvature_scale=local['return_curvature_ratio'], time_budget=local['return_budget'],
                    )
                    if res:
                        r_centers, r_rear, r_opp, r_phases, new_rs = res
                        # For early-return optimization, only switch if we meaningfully shorten opposing-lane hold.
                        if (replan_reason == 'early' and (cur_return_s - new_rs) < 1.2) or not predicted_clearance(r_centers,traffic,ctx['width'],ctx['length'],v_ego_actual):
                            result=(None,meta)
                        else:
                            meta['return_start_s'] = new_rs
                            result=((r_centers,r_rear,r_opp,r_phases,True),meta)
                    else:result=(None,meta)
                except Exception:
                    result=(None,meta)
                finally:
                    if state.get('plan_generation')==generation:
                        state['pending_result']=result
                        state['planning']=False

            threading.Thread(target=_replan_worker, daemon=True).start()
            return
        # Wait until vehicles begin rolling before initial real-time overtake planning.
        cruise_mps = ctx['cruise_kmh'] / 3.6
        if drive_age < 0.25:
            return
        if elapsed-state.get('last_check',-999.)<interval:
            return
        state['last_check'] = elapsed
        rules = ctx['rules']
        ego_ref = rules.reference(cx, cy)
        if ego_ref is None:
            return
        ego_wp = ego_ref['waypoint']
        heading=ego_ref['yaw']
        if abs(wrap(math.radians(yaw_deg-heading)))>math.pi/2:
            heading+=180.
        heading_rad = math.radians(heading)
        hx, hy = math.cos(heading_rad), math.sin(heading_rad)
        live_start=(cx,cy,yaw_deg)
        checkpoints=self.route_checkpoints[key]
        limit=checkpoints[0] if checkpoints else len(current_rows)-1
        anchor=straight_anchor(current_rows,active_index,limit,live_start,heading,ego_wp.lane_width)
        own=pose(actor)
        threats=[]
        for other_key,other in self.actors.items():
            if other_key!=key and other.is_alive:
                ttc=oncoming_threat(own,pose(other),complex(hx,hy),local['oncoming_range'],local['oncoming_ttc'])
                if ttc is not None:
                    threats.append((ttc,other_key))
        state['blocked']=bool(threats and min(threats)[0]<=3.)
        if threats and state.get('skip_oncoming_until',0.)>elapsed:
            self.maybe_plan_parked_detour(key,actor,ctx,state,current_rows,active_index,cruise_mps,elapsed,local)
            return
        if threats:
            ttc,obs_key=min(threats)
            obstacle=self.actors[obs_key]
            observed=pose(obstacle)
            relative=complex(observed['x']-cx,observed['y']-cy)*complex(hx,hy).conjugate()
            clearance_station=relative.real+(ctx['length']+observed['length'])*.5+.8
            closing=max(0.,-(observed['vx']*hx+observed['vy']*hy))
            # Keep detecting at long range. Leave room for a complete lateral transition,
            # both bumpers and a planning tick before the first possible encounter.
            approach=max(cur_speed_mps,cruise_mps,.7)
            span=max(14.,math.sqrt(5.78*ego_wp.lane_width*ctx['wheelbase']/math.tan(math.radians(ctx['planning_steer']))))
            buffer=.5*(ctx['length']+observed['length'])+.8
            trigger=span*(1.+closing/approach)+buffer+(interval+.45)*(approach+closing)
            if relative.real>trigger and ttc>3.5:
                return
            route_limit=self.route_cusps[key][self.route_segments[key]]
            anchor=straight_anchor(current_rows,active_index,route_limit,live_start,heading,ego_wp.lane_width)
            if anchor is None or (complex(current_rows[anchor][0]-cx,current_rows[anchor][1]-cy)*complex(hx,hy).conjugate()).real<clearance_station:
                def clears_obstacle(i):
                    delta=complex(current_rows[i][0]-cx,current_rows[i][1]-cy)*complex(hx,hy).conjugate()
                    heading_error=wrap(math.radians(current_rows[i][2]-heading))
                    return delta.real>=clearance_station and abs(delta.imag)<=min(1.1,ego_wp.lane_width*.25) and abs(heading_error)<=math.radians(15.)
                anchor=next((i for i in range(active_index+1,route_limit+1) if clears_obstacle(i)),None)
            if anchor is None or ttc<=1.:
                self.maybe_plan_parked_detour(key,actor,ctx,state,current_rows,active_index,cruise_mps,elapsed,local)
                return
            axis=complex(hx,hy)
            meet_time=relative.real/(1.5*approach+closing)
            desired_join=clearance_station+span-min(relative.real*.35,closing*meet_time)
            candidates=[]
            for j in range(active_index+1,anchor+1):
                row=current_rows[j]
                station=((complex(*row[:2])-complex(cx,cy))*axis.conjugate()).real
                if station>=desired_join-4. and abs(wrap(math.radians(row[2]-heading)))<math.radians(4.):
                    candidates.append((abs(station-desired_join),j))
            if candidates:
                anchor=min(candidates)[1]
            goal=current_rows[anchor][:3]
            traffic=self.maneuver_traffic(actor)
            scale=self.config.get('rcar2_map_scale',15.5)
            _,yaw_rate,max_speed=self._effective_kinematic_limits(key)
            avoid_speed=adaptive_overtake_speed(cruise_mps/scale,0.,max_speed)*scale
            meta=dict(kind='oncoming',anchor=anchor,obs_key=obs_key,scale=scale,avoid_speed=avoid_speed,v_pass_phy=avoid_speed/scale,lane_width=ego_wp.lane_width,max_speed=max_speed,yaw_rate=yaw_rate)
            generation=state.get('plan_generation',0)+1
            state['plan_generation']=generation
            state['planning']=True
            def plan_avoidance():
                pending=(None,meta)
                try:
                    try:from backend.navigation_limits import lateral_borrow_phases
                    except ModuleNotFoundError:from navigation_limits import lateral_borrow_phases
                    result=oncoming_detour(ctx,live_start,goal,ego_wp,traffic,avoid_speed)
                    if result:
                        phases=lateral_borrow_phases([((complex(*r[:2])-complex(cx,cy))*axis.conjugate()).imag for r in result[0]])
                        pending=((*result,True,phases,True),meta)
                except (ValueError,RuntimeError):
                    pending=(None,meta)
                finally:
                    if state.get('plan_generation')==generation:
                        state['pending_result']=pending
                        state['planning']=False
            threading.Thread(target=plan_avoidance,daemon=True).start()
            return
        if abs(wrap(math.radians(yaw_deg-heading)))>math.radians(22.):
            return
        self.maybe_plan_parked_detour(key,actor,ctx,state,current_rows,active_index,cruise_mps,elapsed,local)
        if state.get('planning') or state.get('pending_result'):
            return
        if anchor is None:
            return
        # Find the nearest slower vehicle ahead in the same lane.
        candidate = None
        for other_key, other_actor in self.actors.items():
            if other_key == key or not other_actor.is_alive:
                continue
            obs = pose(other_actor)
            obs_ref = rules.reference(obs['x'], obs['y'])
            if obs_ref is None or (obs_ref['waypoint'].road_id == ego_wp.road_id and obs_ref['waypoint'].lane_id != ego_wp.lane_id) or abs(wrap(obs['yaw']-heading_rad))>math.radians(35.):
                continue
            dx, dy = obs['x'] - cx, obs['y'] - cy
            along = dx * hx + dy * hy
            lat = -dx * hy + dy * hx
            if along <= .5*ctx['length'] or along>local['overtake_range'] or abs(lat)>.9*ctx['width']:
                continue
            v_obs_meas = max(0.0, ema_map.get(other_key, obs['v']) * math.cos(obs['yaw'] - heading_rad))
            if v_obs_meas >= 0.90 * cruise_mps:
                continue
            if candidate is None or along < candidate[0]:
                candidate = (along, other_key, other_actor, obs, v_obs_meas)
        if candidate is None:
            state['opening_gap'] = False
            return
        along, obs_key, obs_actor, obs, v_obs_map = candidate
        # Trigger overtake proactively BEFORE following_limit slows ego down behind the slow vehicle.
        pass_span=math.sqrt(5.78*ego_wp.lane_width*ctx['wheelbase']/(.84*math.tan(math.radians(ctx['planning_steer']))))
        approach=max(.7,cur_speed_mps,cruise_mps)
        closing=max(0.,approach-v_obs_map)
        follow_lookahead=max(12.,approach*approach/3.+8.)
        trigger=min(local['overtake_range'],max(local['overtake_gap']+4.0,follow_lookahead+3.5,pass_span*closing/approach+.5*(ctx['length']+obs['length'])+1.5+(.65+interval)*closing))
        if along>trigger:
            state['opening_gap']=False
            return
        scale = self.config.get('rcar2_map_scale', 15.5)
        v_obs_phy = v_obs_map / scale
        # Verify the local opposing-lane corridor near ego/obstacle is clear of other vehicles.
        obs_wp_ref = rules.reference(obs['x'], obs['y'])
        adj = ego_wp.get_left_lane() or (obs_wp_ref['waypoint'].get_left_lane() if obs_wp_ref else None)
        adjacent_same_direction = False
        if adj is not None and str(adj.lane_type).split('.')[-1] == 'Driving':
            adj_ref = rules.reference(adj.transform.location.x, adj.transform.location.y)
            adjacent_same_direction = adj_ref is not None and abs(wrap(math.radians(adj_ref['yaw'] - heading))) < math.radians(15.) and rules.transition_allowed(ego_ref, adj_ref)
        opposing_clear = bool(ctx['closed_course'] or adjacent_same_direction)
        if opposing_clear and adj is not None:
            adj_x, adj_y = adj.transform.location.x, adj.transform.location.y
            opp_check_len = min(38.0, along + pass_span + 10.0)
            for other_key, other_actor in self.actors.items():
                if other_key in (key, obs_key) or not other_actor.is_alive:
                    continue
                op = pose(other_actor)
                along_opp = (op['x'] - cx) * hx + (op['y'] - cy) * hy
                lat_adj = -(op['x'] - adj_x) * hy + (op['y'] - adj_y) * hx
                if -5.0 <= along_opp <= opp_check_len and abs(lat_adj) < 2.8:
                    opposing_clear = False
                    break
        if not opposing_clear:
            state['opening_gap'] = False
            return
        state['opening_gap'] = False
        _, yaw_rate, max_speed = self._effective_kinematic_limits(key)
        cruise_phy = min(max_speed, ctx['cruise_kmh'] / (3.6 * scale))
        v_pass_phy = adaptive_overtake_speed(cruise_phy, v_obs_phy, max_speed)
        v_pass_map = v_pass_phy * scale
        obs_for_plan = dict(obs, v=v_obs_map)
        obs_buf45 = body_polygon(obs['x'], obs['y'], math.degrees(obs['yaw']), obs['width'], obs['length']).buffer(0.45)
        roadmap = ctx['roadmap']
        live_start = (cx, cy, yaw_deg)
        goal = current_rows[anchor][:3]
        local_rules=LaneRules(ctx['road_map'],ego_wp,ctx['traffic_settings'],live_start,goal)
        other_traffic=self.maneuver_traffic(actor,obs_key)
        boost_order = (False,True)
        meta = dict(kind='pass',anchor=anchor,obs_key=obs_key, v_obs_map=v_obs_map, v_obs_phy=v_obs_phy, v_pass_phy=v_pass_phy, scale=scale, max_speed=max_speed, yaw_rate=yaw_rate, along=along)
        generation=state.get('plan_generation',0)+1
        state['plan_generation']=generation
        state['planning'] = True

        def _plan_worker():
            try:
                try:
                    from backend.lane_route import quintic_parked_pass
                except ModuleNotFoundError:
                    from lane_route import quintic_parked_pass
                def dynamic_free(x, y, yaw):
                    return roadmap.exact(x, y, yaw)
                chosen = None
                for use_boost in boost_order:
                    res = quintic_parked_pass(
                        ctx['locate_driving'], live_start, goal,
                        ctx['wheelbase'], ctx['planning_steer'],
                        ctx['width'], ctx['length'], ctx['rear_offset'],
                        dynamic_free, local_rules, [(obs_for_plan, obs_buf45)], True,
                        cruise_speed=cruise_mps, pass_speed=v_pass_map, boost_approach=use_boost,
                        time_budget=local['overtake_budget'], initial_speed=cur_speed_mps,
                    )
                    if not res:
                        continue
                    centers, rear_samples, opposing, phases = res
                    clr_end = min(len(centers), phases[3] + 6) if phases else len(centers)
                    if not predicted_clearance(centers[:clr_end],other_traffic,ctx['width'],ctx['length'],v_pass_map):
                        continue
                    rejoin_rem = math.hypot(goal[0] - centers[phases[3]][0], goal[1] - centers[phases[3]][1])
                    flat_len = math.hypot(centers[phases[2]][0] - centers[phases[1]][0], centers[phases[2]][1] - centers[phases[1]][1])
                    if not use_boost and (rejoin_rem < 3.5 or flat_len > 4.0):
                        chosen = (centers, rear_samples, opposing, phases, False)
                        continue
                    chosen = (centers, rear_samples, opposing, phases, use_boost)
                    break
                pending=(chosen,meta)
            except Exception:
                pending=(None,meta)
            finally:
                if state.get('plan_generation')==generation:
                    state['pending_result']=pending
                    state['planning']=False

        threading.Thread(target=_plan_worker, daemon=True).start()

    def maybe_plan_parked_detour(self,key,actor,ctx,state,rows,index,cruise,elapsed,local):
        checkpoints=self.route_checkpoints[key]
        limit=checkpoints[0] if checkpoints else len(rows)-1
        limit=min(limit,self.route_cusps[key][self.route_segments[key]])
        if self.route_gears[key][index]<0:
            return
        distance=0.
        window=[rows[index]]
        for i in range(index+1,limit+1):
            distance+=math.hypot(rows[i][0]-rows[i-1][0],rows[i][1]-rows[i-1][1])
            if distance>local['parked_range']:
                break
            window.append(rows[i])
        if distance<8.:
            return
        nearby=[]
        stopped_since=state.setdefault('stopped_since',{})
        for obs_key,other in self.actors.items():
            if other.id==actor.id or not other.is_alive:
                continue
            seen=pose(other)
            if seen['v']>.10:
                stopped_since.pop(obs_key,None)
                continue
            since=stopped_since.setdefault(obs_key,elapsed)
            spec=self.specs.get(obs_key)
            parked=not spec or actor_route_speed(self.config,spec)<=0. or obs_key in getattr(self,'arrival_latched',())
            if (not parked and elapsed-since<local['parked_duration']) or math.hypot(seen['x']-window[0][0],seen['y']-window[0][1])>local['parked_range']-4.:
                continue
            polygon=body_polygon(seen['x'],seen['y'],math.degrees(seen['yaw']),seen['width'],seen['length']).buffer(local['parked_clearance'])
            contact=parked_contact(window,polygon,ctx['width'],ctx['length'])
            if contact is not None:
                nearby.append((contact,obs_key,polygon))
        if not nearby:
            return
        contact,obs_key,polygon=min(nearby,key=lambda entry:entry[0][0])
        if contact[1]>=len(window)-1:
            return
        scale=self.config.get('rcar2_map_scale',15.5)
        _,yaw_rate,max_speed=self._effective_kinematic_limits(key)
        cruise_kmh=self.trajectories[key][0]
        cruise_phy=min(max_speed,cruise_kmh/(3.6*scale))
        pass_speed=adaptive_overtake_speed(cruise_phy,0.,max_speed)*scale
        speed=max(.35,min(cruise,local['parked_speed']))
        traffic=self.maneuver_traffic(actor,obs_key)+[(polygon,0.,0.)]
        meta=dict(kind='parked',obs_key=obs_key,origin_index=index,scale=scale,avoid_speed=speed,v_pass_phy=pass_speed/scale,max_speed=max_speed,yaw_rate=yaw_rate,cruise_kmh=cruise_kmh)
        generation=state.get('plan_generation',0)+1
        state['plan_generation']=generation
        state['planning']=True

        def plan():
            try:
                result=parked_detour(ctx,window,contact,traffic,max(speed,pass_speed),local['parked_departure'])
                if result:
                    centers,directions,anchor,departure,phases=result
                    meta.update(anchor=index+anchor,departure=index+departure,phases=phases)
                    pending=((centers,directions,True,phases,True),meta)
                else:pending=(None,meta)
            except (ValueError,RuntimeError):
                pending=(None,meta)
            finally:
                if state.get('plan_generation')==generation:
                    state['pending_result']=pending
                    state['planning']=False

        threading.Thread(target=plan,daemon=True).start()

    def maneuver_traffic(self,actor,exclude=None):
        excluded_actor=self.actors.get(exclude)
        return [(body_polygon(row['x'],row['y'],math.degrees(row['yaw']),row['width'],row['length']).buffer(.35),row['vx'],row['vy'])
                for row in (pose(other) for other in self.world.get_actors().filter('vehicle.*') if other.is_alive and other.id!=actor.id and (excluded_actor is None or excluded_actor.id!=other.id))]

    def navigation_step(self):
        resetting=self.status=='resetting';arrived=[]
        try:
            _dbg=f'/tmp/nav_dbg.txt'
            import os as _os
            if not _os.path.exists(_dbg):
                open(_dbg,'w').write('status=%s replay=%s\n' % (self.status, {{k: len(v) for k, v in self.__dict__.get('replay', {{}}).items()}}))
        except Exception: pass
        # 运行期间按 tick 记录实际走过的位姿，复位时倒序回放
        if self.status=='running':
            trace=self.__dict__.setdefault('trace',{})
            for _k,_a in self.actors.items():
                if not _a.is_alive:continue
                _t = _a.get_transform()
                _tr = trace.setdefault(_k, [])
                cx, cy = body_center(_a, _t)
                if not _tr or math.hypot(cx - _tr[-1][0], cy - _tr[-1][1]) > 0.15:
                    _tr.append((cx, cy, _t.rotation.yaw))
                    if len(_tr)>40000:_tr.pop(0)
        ego=self.actors.get('ego');p=pose(ego) if ego and ego.is_alive else None
        nav_now = self.world.get_snapshot().timestamp.elapsed_seconds
        prev_nav = self.__dict__.get('last_nav_time')
        step_dt = self.config.get('dt', .05) if prev_nav is None else max(.015, min(.12, nav_now - prev_nav))
        self.last_nav_time = nav_now
        for key,a in self.actors.items():
            if not a.is_alive:raise ValueError('受控actor已被外部程序删除')
            sp=self.specs[key];is_ego=key=='ego'
            if resetting:
                if key in self.replay:arrived.append(self.replay_step(key,a,is_ego))
                else:a.apply_control(carla.VehicleControl(brake=1.));arrived.append(False)
                continue
            if actor_route_speed(self.config, sp) <= 0.0:
                a.apply_control(carla.VehicleControl(brake=1.))
                arrived.append(True)
                continue
            start_delay = max(0., float(sp.get('start_delay_s', 0.) or 0.))
            start_elapsed = max(0., nav_now - (self.epoch if self.epoch is not None else nav_now))
            if start_delay_remaining(start_elapsed, start_delay) > 0.:
                a.apply_control(carla.VehicleControl(brake=1.))
                self.actor_target_speeds[key] = 0.
                if key not in self.start_delay_notified:
                    event(car_name(key) + ' 启动延迟 %.1f 秒，等待开始' % start_delay)
                    self.start_delay_notified.add(key)
                arrived.append(False)
                continue
            if key in self.start_delay_notified:
                event(car_name(key) + ' 启动延迟结束，开始行驶')
                self.start_delay_notified.remove(key)
            parameters=self.virtual_parameters(key)
            arrival=self.actor_parameter(key,'planning','arrival_distance')
            planned_goal = self.__dict__.get('planned_goals', {}).get(key, {}).get('actual')
            goal = planned_goal[:2] if planned_goal else (sp['goal_x'], sp['goal_y'])
            tf = a.get_transform()
            cx, cy = body_center(a, tf)
            distance = math.hypot(cx - goal[0], cy - goal[1])
            agent = self.agents.get(key)
            desired_yaw = planned_goal[2] if planned_goal else sp.get('goal_yaw', 90)
            heading_error = wrap(math.radians(desired_yaw - tf.rotation.yaw))
            reached=distance<arrival and abs(heading_error)<math.radians(parameters['final_heading_tolerance'])
            if key in self.arrival_latched or agent is None:
                try:
                    open('/tmp/brake_reason.txt','a').write('%s reached=%s agent_none=%s dist=%.1f arr=%.1f goal=(%.1f,%.1f) loc=(%.1f,%.1f)\n' % (key,reached,agent is None,distance,self.config['arrival_distance'],goal[0],goal[1],cx,cy))
                except Exception:pass
                a.apply_control(carla.VehicleControl(brake=1.))
                arrived.append(velocity(a) < .1)
                continue
            if key in self.__dict__.get('dynamic_overtake_ctx',{}) and not resetting:
                self.maybe_plan_dynamic_overtake(key, a, cx, cy, tf.rotation.yaw, velocity(a), self.world.get_snapshot().timestamp.elapsed_seconds)
            path = self.routes[key]
            cruise, curvature, wheelbase, steer, steering_curve = self.trajectories[key]
            road_limit = a.get_speed_limit()
            if road_limit > 0:
                cruise = min(cruise, road_limit)
            index = self.route_index[key]
            segment = self.route_segments[key]
            segment_end = self.route_cusps[key][segment]
            direction = self.route_gears[key][max(0, segment_end - 1)]
            checkpoints = self.__dict__.get('route_checkpoints', {}).get(key)
            checkpoint = checkpoints[0] if checkpoints else segment_end
            search_end = min(segment_end, max(index, checkpoint))
            index = min(range(index, min(search_end + 1, index + 40)),
                        key=lambda i: math.hypot(path[i][0] - cx, path[i][1] - cy))
            self.route_index[key] = index
            checkpoint_tolerance=self.route_checkpoint_tolerances.get(key,{}).get(checkpoint,arrival)
            if checkpoints and index==checkpoint and math.hypot(path[checkpoint][0]-cx,path[checkpoint][1]-cy)<=checkpoint_tolerance:
                checkpoints.popleft()
                self.route_checkpoint_tolerances.get(key,{}).pop(checkpoint,None)
            samples = self.navigation_samples[key]
            cusp_distance = math.hypot(path[segment_end][0] - cx, path[segment_end][1] - cy)
            cusp_remaining = sum(math.hypot(b[0] - c[0], b[1] - c[1]) for c, b in zip(path[index:segment_end], path[index + 1:segment_end + 1]))
            changing_gear = segment < len(self.route_cusps[key]) - 1
            if changing_gear and cusp_distance < .14 and (not checkpoints or index >= segment_end - 1):
                a.apply_control(carla.VehicleControl(brake=1.0, reverse=direction < 0))
                if velocity(a) < .06:
                    self.route_segments[key] += 1
                    self.route_index[key] = segment_end
                    event(car_name(key) + ' 换挡点已停车，切换' + ('倒挡' if self.route_gears[key][segment_end] < 0 else '前进挡'))
                arrived.append(False)
                continue
            terminal=terminal_state(cx,cy,math.radians(tf.rotation.yaw),velocity(a),(goal[0],goal[1],desired_yaw),samples,index,arrival,parameters)
            if direction < 0 and not checkpoints:
                terminal['stop'] = terminal['distance'] < .09 or (index >= len(path) - 2 and terminal['distance'] < .25)
                terminal['speed_limit'] = 3.6 * math.sqrt(1.2 * max(0.0, terminal['distance'] - .04))
            if terminal['stop'] and not checkpoints:
                self.arrival_latched.add(key)
                a.apply_control(carla.VehicleControl(brake=1.0))
                arrived.append(velocity(a) < .1)
                if not terminal['accurate']:
                    event(car_name(key) + ' 已触发终点停车保护，位置误差 %.2f m，航向误差 %.1f°' % (terminal['distance'], math.degrees(terminal['heading_error'])), 'warning')
                continue
            peak = max(abs(k) for k in curvature[index:index + 40])
            curvature_limit, yaw_rate_limit, _ = self._effective_kinematic_limits(key)
            geometry=self.__dict__.get('effective_algorithms',{}).get(car_name(key),{}).get('model',{}).get('geometry',{})
            curvature_limit=geometry.get('curvature_limit',curvature_limit)
            corner_speed=corner_speed_kmh(peak,wheelbase,steer,steering_curve,self.track_widths[key] if curvature_limit is not None else 0.,parameters['lateral_acceleration'])
            if yaw_rate_limit is not None and peak > 1e-6:
                corner_speed = min(corner_speed, 3.6 * yaw_rate_limit / peak)
            profile = self.__dict__.get('corner_profiles', {}).get(key)
            stopping_speed = math.inf if checkpoints else terminal['speed_limit']
            if changing_gear:
                stopping_speed = min(stopping_speed, 3.6 * math.sqrt(1.2 * max(0.0, cusp_remaining - .04)))
            if profile:
                target_speed = min(profile[index], corner_speed, stopping_speed)
                if road_limit > 0.:
                    target_speed = min(target_speed, road_limit)
            else:
                target_speed = min(cruise, corner_speed, stopping_speed)
            overtake = self.__dict__.get('overtake_profiles', {}).get(key)
            if overtake:
                stations, speeds = overtake
                elapsed = self.world.get_snapshot().timestamp.elapsed_seconds
                drive_age = elapsed - self.drive_started.setdefault(key, elapsed)
                left, right = max(0, index - 1), min(index + 1, len(path) - 1)
                dx, dy = path[right][0] - path[left][0], path[right][1] - path[left][1]
                ratio = ((cx - path[left][0]) * dx + (cy - path[left][1]) * dy) / max(1e-9, dx * dx + dy * dy)
                station = stations[left] + min(1., max(0., ratio)) * (stations[right] - stations[left])
                # Positive preview breaks the standstill fixed point while the
                # time ramp still starts the virtual target at zero.
                if station < .10:
                    station = min(.10, station + .035 * smooth_fraction(drive_age / .75))
                slot = min(len(speeds) - 2, max(0, bisect_right(stations, station) - 1))
                fraction = (station - stations[slot]) / max(1e-9, stations[slot + 1] - stations[slot])
                desired = speeds[slot] + fraction * (speeds[slot + 1] - speeds[slot])
                if drive_age < 1.:
                    desired *= smooth_fraction(drive_age)
                target_speed = min(desired, road_limit) if road_limit > 0. else desired
                corner_speed = stopping_speed = target_speed
            dyn_state = self.__dict__.get('dynamic_overtake_state', {}).get(key) or {}
            if dyn_state.get('active') and dyn_state.get('avoid_speed') is not None:
                target_speed=min(target_speed,3.6*dyn_state['avoid_speed'])
            if dyn_state.get('opening_gap') and not dyn_state.get('active'):
                target_speed = min(target_speed, dyn_state.get('gap_yield_kmh', target_speed))
            overtake_obs_key = dyn_state.get('obs_key') if dyn_state.get('active') else None
            overtake_obs_actor = self.actors.get(overtake_obs_key) if overtake_obs_key else None
            traffic = [pose(b) for b in self.world.get_actors().filter('vehicle.*') if b.id != a.id and b.is_alive and (overtake_obs_actor is None or b.id != overtake_obs_actor.id)] if self.world else []
            scheduled_speed = target_speed
            target_speed,emergency=following_limit(pose(a),path,index,traffic,target_speed,parameters['min_gap'])
            if dyn_state.get('blocked'):
                target_speed,emergency=0.,True
            overtake_guard = None
            if overtake_obs_actor is not None and overtake_obs_actor.is_alive:
                # Real-time physical clearance guard against the moving obstacle being overtaken:
                # avoid false braking for space the moving obstacle is vacating, while braking immediately if too close
                # and blocking premature steering back into the obstacle's side during return.
                own_p, obs_p = pose(a), pose(overtake_obs_actor)
                dx_o, dy_o = obs_p['x'] - own_p['x'], obs_p['y'] - own_p['y']
                along_o = dx_o * math.cos(own_p['yaw']) + dy_o * math.sin(own_p['yaw'])
                lat_signed_o = -dx_o * math.sin(own_p['yaw']) + dy_o * math.cos(own_p['yaw'])
                lat_o = abs(lat_signed_o)
                gap_now = vehicle_gap(a, overtake_obs_actor)
                overtake_guard = (along_o, lat_signed_o, gap_now, own_p['length'], obs_p['length'])
                if along_o > 0.0 and lat_o < (own_p['width'] + obs_p['width']) * 0.5 + 0.20 and gap_now < 0.65:
                    emergency = True
                    target_speed = 0.0
            hold_reason = '安全跟车或避障' if emergency else '规划限速' if target_speed < .05 else None
            previous_reason = self.speed_hold_reasons.get(key)
            if hold_reason != previous_reason:
                if hold_reason:
                    event(car_name(key) + ' 等待开始：' + hold_reason)
                    self.speed_hold_reasons[key] = hold_reason
                elif previous_reason:
                    event(car_name(key) + ' 等待结束，恢复行驶')
                    self.speed_hold_reasons.pop(key, None)
            self.__dict__.setdefault('launch_allowed', {})[key] = not emergency and target_speed > 0. and target_speed >= scheduled_speed - 1e-6
            self.actor_target_speeds[key]=direction*target_speed/3.6
            agent.set_target_speed(target_speed)
            u = agent.run_step()
            if direction < 0:
                error = target_speed / 3.6 - velocity(a)
                u.throttle=max(0.,min(parameters['reverse_throttle_limit'],parameters['reverse_throttle_offset']+parameters['reverse_throttle_gain']*error)) if target_speed>.05 and error>-.05 else 0.
                u.brake=min(1.,max(0.,-error*parameters['reverse_brake_gain'])) if error<-.05 else 0.
                u.reverse, u.manual_gear_shift, u.gear = True, True, -1
            else:
                u.reverse, u.manual_gear_shift = False, False
            if self.config.get('mode') in ('virtual', 'synchronized'):
                elapsed = nav_now
                if direction > 0:
                    try:from backend.trajectory_control import LowSpeedSpeedController
                    except ModuleNotFoundError:from trajectory_control import LowSpeedSpeedController
                    spd_ctrl = self.__dict__.setdefault('speed_controllers', {}).get(key)
                    if spd_ctrl is None:
                        spd_ctrl = LowSpeedSpeedController(parameters)
                        self.speed_controllers[key] = spd_ctrl
                    u.throttle, u.brake = spd_ctrl.step(velocity(a), target_speed / 3.6, step_dt, scale=self.config.get('rcar2_map_scale', 15.5))
                if target_speed > .05 and u.throttle > 0.0 and u.brake == 0.0:
                    self.launch_started.setdefault(key, elapsed)
                    if direction > 0 and target_speed < 20.0:
                        u.manual_gear_shift, u.gear = True, 1
                limit,first_motion=synchronized_launch_limit(elapsed,velocity(a)*3.6,target_speed,self.first_motion.get(key),parameters['launch_throttle'])
                self.first_motion[key] = first_motion
                u.throttle = min(u.throttle, limit)
            if uses_lane_centerline(self.config.get('mode')):
                tracking_samples = samples[:search_end + 1] if checkpoint < segment_end else samples
                u.steer,tracking=tracking_steer(cx,cy,math.radians(tf.rotation.yaw),velocity(a),tracking_samples,index,wheelbase,steer,steering_curve,previous=a.get_control().steer,dt=step_dt,track_width=self.track_widths[key],direction=direction,parameters=parameters)
                if curvature_limit is not None:
                    inner_limit = steering_for_curvature(curvature_limit, wheelbase, self.track_widths[key])
                    available_angle = math.radians(steer) * steering_scale(velocity(a) * 3.6, steering_curve)
                    normalized_limit = min(1.0, inner_limit / max(1e-6, available_angle))
                    u.steer = max(-normalized_limit, min(normalized_limit, u.steer))
            if overtake_guard is not None and not dyn_state.get('completed'):
                along_o, lat_signed_o, gap_now, own_len, obs_len = overtake_guard
                # Last-line lateral guard: never steer sideways into the overtaken obstacle while still alongside it.
                if -0.5 * (own_len + obs_len) - 0.60 < along_o < 0.5 * (own_len + obs_len) + 0.35 and gap_now < 0.85:
                    if lat_signed_o > 0.20:
                        u.steer = min(u.steer, 0.0)
                    elif lat_signed_o < -0.20:
                        u.steer = max(u.steer, 0.0)
            if emergency:u.throttle=0.;u.brake=1.
            if is_ego:self.control.update(target_speed_kmh=target_speed,corner_speed_kmh=corner_speed,following_brake=float(emergency))
            if is_ego:
                self.control.update(tracking_lateral=tracking['lateral'], tracking_heading=tracking['heading_error'], steering_feedforward=tracking['feedforward'], remaining_distance=terminal['remaining'])
            if is_ego:self.control.update(throttle=u.throttle,brake=u.brake,steer=u.steer)
            a.apply_control(u);arrived.append(False)
        if arrived and all(arrived):self.status='ready' if resetting else 'completed';self.brake_all();self.restore();event('导航归位完成' if resetting else '路线任务完成')
    def any_actor(self):
        """默认操作对象：优先 1 号车（ego），否则任意一辆在场景里的车。"""
        if 'ego' in self.actors:return 'ego'
        return next(iter(self.actors),None)
    def camera_enable(self,view='follow',actor=None):
        if not self.actors:raise ValueError('请先在场景编排生成车辆')
        # 允许把相机挂到任意一辆受控车上（1/2/3 号车）
        if actor and actor in self.actors:self.camera_actor=actor
        else:self.camera_actor=getattr(self,'camera_actor',None) or self.any_actor()
        if self.camera_actor not in self.actors:self.camera_actor=self.any_actor()
        self.camera_view=view
        if self.camera:self.update_camera();return
        bp=self.world.get_blueprint_library().find('sensor.camera.rgb')
        for k,v in [('image_size_x','1280'),('image_size_y','720'),('fov','90'),('sensor_tick','0.05')]:bp.set_attribute(k,v)
        self.camera=self.world.spawn_actor(bp,carla.Transform());self.update_camera()
        frames=self.camera_queue
        def receive(image):
            try:frames.put_nowait(image)
            except queue.Full:
                try:frames.get_nowait()
                except queue.Empty:pass
                try:frames.put_nowait(image)
                except queue.Full:pass
        self.camera.listen(receive);event('RGB相机已启用')
    def camera_disable(self):
        if self.video:
            return
        if self.camera and self.camera.is_alive:
            self.camera.stop()
            self.camera.destroy()
        self.camera=None
        self.last_camera_frame=None
        self.camera_queue=queue.Queue(maxsize=3)
    def update_camera(self):
        key=getattr(self,'camera_actor',None) or self.any_actor()
        if key not in self.actors or not self.actors[key].is_alive:key=self.any_actor()
        if not self.camera or key not in self.actors:return
        tf=self.actors[key].get_transform();p=tf.location
        if self.camera_view=='top':cam=carla.Transform(carla.Location(x=p.x,y=p.y,z=p.z+42),carla.Rotation(pitch=-89.9,yaw=90))
        elif self.camera_view=='front':
            # 前视：抬到车顶上方、往前探出一点并轻微下俯，避免镜头贴进车身
            import math as _m
            f=tf.get_forward_vector();_yaw=tf.rotation.yaw
            cam=carla.Transform(
                carla.Location(x=p.x+f.x*2.4,y=p.y+f.y*2.4,z=p.z+2.3),
                carla.Rotation(pitch=-8.0,yaw=_yaw))
        else:
            f=tf.get_forward_vector();cam=carla.Transform(carla.Location(x=p.x-f.x*9,y=p.y-f.y*9,z=p.z+6),carla.Rotation(pitch=-18,yaw=tf.rotation.yaw))
        self.camera.set_transform(cam)
    def camera_process(self):
        if not self.camera:return
        import cv2
        image=None
        while True:
            try:image=self.camera_queue.get_nowait()
            except queue.Empty:break
        if image is None:return
        a=np.frombuffer(image.raw_data,dtype=np.uint8).reshape(image.height,image.width,4)[:,:,:3].copy()
        ok,data=cv2.imencode('.jpg',a,[cv2.IMWRITE_JPEG_QUALITY,82])
        if ok:
            tmp=RUNTIME/'camera.next.jpg';tmp.write_bytes(data.tobytes());tmp.replace(RUNTIME/'camera.jpg');self.last_camera_frame=image.frame
        if self.video:self.video.write(a);self.video_frames+=1
    def video_command(self,enabled):
        import cv2
        if enabled:
            if self.video:return dict(recording=True)
            if self.world.get_settings().no_rendering_mode:raise ValueError('当前世界关闭渲染，无法录制RGB视频')
            self.camera_enable(self.camera_view);folder=RUNTIME/'videos';folder.mkdir(exist_ok=True);self.video_path=folder/(time.strftime('%Y%m%d-%H%M%S')+'.avi')
            self.video=cv2.VideoWriter(str(self.video_path),cv2.VideoWriter_fourcc(*'MJPG'),20.,(1280,720));self.video_frames=0
            if not self.video.isOpened():self.video=None;raise ValueError('视频编码器不可用')
            return dict(recording=True,path=str(self.video_path))
        if self.video:
            self.video.release();self.video=None;path=self.video_path;frames=self.video_frames
            encoder=os.environ.get('CARLADT_FFMPEG')
            if encoder and frames:
                def transcode():
                    r=subprocess.run([encoder,'-hide_banner','-loglevel','error','-y','-i',str(path),'-c:v','libx264','-pix_fmt','yuv420p','-movflags','+faststart',str(path.with_suffix('.mp4'))],stdout=subprocess.PIPE,stderr=subprocess.PIPE,universal_newlines=True)
                    event('视频MP4已保存：'+path.with_suffix('.mp4').name if r.returncode==0 else 'MP4编码失败；原始AVI保留', 'info' if r.returncode==0 else 'error')
                threading.Thread(target=transcode,daemon=True).start()
            event('原始视频已保存：'+path.name)
        return dict(recording=False,path=str(self.video_path) if self.video_path else None)
    def step(self):
        try:
            if self.owns_clock:
                if not self.world.get_settings().synchronous_mode:
                    raise ValueError('世界同步模式被外部修改；已停止控制')
            else:
                # 异步模式：只在出现新帧时推进一次控制，避免重复下发同一帧
                frame=self.world.get_snapshot().frame
                if frame==getattr(self,'last_step_frame',None):
                    self.camera_process();return
                self.last_step_frame=frame
            if self.status in ['running','resetting']:
                if getattr(self,'sync_held',False):self.brake_all()
                else:self.navigation_step()
            elif self.status=='manual':
                if time.monotonic()-self.last_manual>.35:self.brake_all()
                self.update_camera()
            elif self.status=='stopping':
                self.brake_all();self.brake_steps+=1
                if all(velocity(a)<.08 for a in self.actors.values() if a.is_alive):self.status='stopped';self.restore();event('车辆已驻车')
            if self.owns_clock:
                self.update_camera();frame=self.world.tick(5.)
                # tick RPC completion can precede delivery of the client-side
                # snapshot. Never run the next controller step on a stale frame.
                snapshot=self.world.get_snapshot()
                if snapshot.frame<frame:snapshot=self.world.wait_for_tick(3.)
                if snapshot.frame!=frame:raise ValueError('仿真帧被外部客户端推进，已停止争用世界时钟')
            self.camera_process()
        except Exception as e:
            import traceback as _tb
            open('/tmp/worker_error.txt','a').write(_tb.format_exc()+os.linesep)
            event(str(e),'error');self.brake_all()
            self.status='error';self.restore()
    def sample(self):
        snap=self.world.get_snapshot();elapsed=snap.timestamp.elapsed_seconds
        v=pose(self.actors['ego']) if 'ego' in self.actors and self.actors['ego'].is_alive else None
        obstacles=[dict(id=k,**pose(a)) for k,a in self.actors.items() if k!='ego' and a.is_alive]
        gaps=[vehicle_gap(self.actors['ego'],a) for k,a in self.actors.items() if k!='ego' and a.is_alive] if v else []
        if v:
            u=self.actors['ego'].get_control();self.control.update(throttle=u.throttle,brake=u.brake,steer=u.steer)
        phase='RESETTING' if self.status=='resetting' else 'MANUAL' if self.status=='manual' else 'NAVIGATION'
        telemetry={}
        for key,actor in self.actors.items():
            if not actor.is_alive:
                continue
            control=actor.get_control()
            path=self.__dict__.get('navigation_samples',{}).get(key) or []
            index=min(self.__dict__.get('route_index',{}).get(key,0),len(path)-1)
            stopped = key in self.__dict__.get('arrival_latched', set()) or self.status not in ('running', 'resetting') or (self.status == 'running' and key in self.__dict__.get('parked', set()))
            desired=0. if stopped else self.__dict__.get('actor_target_speeds',{}).get(key)
            reference=None
            steering=None
            command_curvature=None
            if path:
                reference=dict(x=path[index][0],y=path[index][1],yaw=math.radians(path[index][2]),v=desired,forward_speed=desired,yaw_rate=desired*path[index][3] if desired is not None else None)
            profile=self.__dict__.get('trajectories',{}).get(key)
            if profile:
                _,_,wheelbase,max_steer,curve=profile
                try:from backend.trajectory_control import steering_scale
                except ModuleNotFoundError:from trajectory_control import steering_scale
                inner=math.radians(max_steer)*steering_scale(velocity(actor)*3.6,curve)*control.steer
                track=self.__dict__.get('track_widths',{}).get(key,0.)
                command_curvature = curvature_for_steering(inner, wheelbase, track)
                steering = math.atan(wheelbase * command_curvature)
            launch_at = self.__dict__.get('launch_started', {}).get(key)
            launching = self.status == 'running' and launch_at is not None and elapsed - launch_at <= 1.5 and control.throttle > 0.0 and control.brake == 0.0
            launch_speed = None
            telemetry[key]=dict(reference=reference,desired_speed_m_s=desired,throttle=control.throttle,brake=control.brake,steer=control.steer,steering_command_rad=steering,steering_curvature=command_curvature,launching=launching,launch_speed=launch_speed)
        return dict(source='live',vehicle_semantics='carla_virtual_ros_physical',t=max(0.,elapsed-(self.epoch if self.epoch is not None else elapsed)),world_elapsed_seconds=elapsed,frame=snap.frame,phase=phase,status=self.status,vehicle_telemetry=telemetry,
            virtual=v,physical=None,obstacles=obstacles,error=None,reference_path=(self.routes.get('ego') or next((self.routes[k] for k in self.actors if k in self.routes),[])),reference_routes={k:[[p[0],p[1]] for p in v] for k,v in self.routes.items()},windows=None,collisions=list(self.collisions),reference=None,control=self.control,gap=min(gaps) if gaps else None,iou=None,
            camera=bool(self.camera and self.last_camera_frame is not None),camera_frame=self.last_camera_frame,video=bool(self.video),received_at=time.time(),planned_goals=self.__dict__.get('planned_goals', {}),planned_starts=self.__dict__.get('planned_starts', {}),owned_actor_ids=[a.id for a in self.actors.values() if a.is_alive],traffic_decision=self.intersection_decision.snapshot() if self.status=='running' and 'ego' not in self.__dict__.get('arrival_latched',set()) and self.__dict__.get('intersection_decision') else None,traffic_routes=self.__dict__.get('traffic_route_audits',{}))
    def action(self,msg):
        action=msg['action']
        if action=='planning_surface':
            self.require_world()
            import hashlib
            from shapely.geometry import mapping
            try:from backend.maneuver_route import driving_surface
            except ModuleNotFoundError:from maneuver_route import driving_surface
            road_map=self.world.get_map()
            geometry=extract_map(road_map)
            surface=driving_surface(road_map).context
            return dict(map_name=geometry['name'],map_hash=hashlib.sha256(road_map.to_opendrive().encode()).hexdigest(),bounds=geometry['bbox'],surface=mapping(surface))
        if action=='map_geometry':
            self.require_world();return extract_map(self.world.get_map())
        if action=='connect':return self.connect(msg.get('host','127.0.0.1'),msg.get('port',2000))
        if action=='shutdown':self.cleanup();self.shutdown=True;return {}
        self.require_world()
        if action=='spawn':return self.spawn(msg['actor'])
        if action=='rebuild':return self.rebuild(msg['config'],msg['actors'],msg.get('destroy_all',False))
        if action == 'start':
            planning_id = msg['config'].get('planning_id')
            try:
                with cancellation_scope(lambda: planning_id in CANCELLED_PLANS):
                    return self.start(msg['config'], msg['actors'])
            except PlanningCancelled:
                self.request_stop()
                self.routes, self.navigation_samples, self.planned_starts, self.planned_goals = {}, {}, {}, {}
                self.traffic_route_audits = {}
                event('轨迹规划已取消')
                return dict(status=self.status, planning_cancelled=True)
        if action=='reset':return self.reset(msg['config'],msg['actors'])
        if action=='stop':return self.request_stop()
        if action=='sync_hold':return self.sync_hold(msg['hold'])
        if action=='camera':
            if msg.get('enabled') is False:
                self.camera_disable()
                return dict(enabled=False)
            self.camera_enable(msg.get('view','follow'),msg.get('actor'))
            return dict(enabled=True,view=self.camera_view,actor=getattr(self,'camera_actor',None) or self.any_actor())
        if action=='video':return self.video_command(msg.get('enabled',False))
        if action=='manual':
            if self.status in ['running','preparing','resetting','stopping']:raise ValueError('请先停止自动任务')
            if not self.actors:raise ValueError('请先生成要控制的车辆')
            # 允许手动驾驶任意一辆受控车（1/2/3 号车）
            _key=msg.get('actor') or self.any_actor()
            if _key not in self.actors:_key=self.any_actor()
            if msg.get('release'):self.brake_all();self.status='stopped';self.restore();return {}
            values=[float(msg.get(k,0)) for k in ('throttle','brake','steer')]
            if not all(math.isfinite(x) for x in values):self.brake_all();raise ValueError('驾驶输入必须为有限数值')
            if not self.config:
                self.config=dict(dt=.05,mode='virtual');self.epoch=self.world.get_snapshot().timestamp.elapsed_seconds
            if self.status!='manual':
                self.config['mode']='virtual';self.claim(allow_async=True);self.epoch=self.world.get_snapshot().timestamp.elapsed_seconds
            self.status='manual';self.last_manual=time.monotonic()
            th=max(0.,min(.8,float(msg.get('throttle',0))));br=max(0.,min(1.,float(msg.get('brake',0))));st=max(-.7,min(.7,float(msg.get('steer',0))))
            # Q 键切换前进/倒挡：倒挡时用 reverse + 负挡位，油门语义不变
            _reverse=bool(msg.get('reverse'))
            _ctl=carla.VehicleControl(throttle=0. if br else th,brake=br,steer=st)
            if not br:
                _ctl.manual_gear_shift=True
                _ctl.gear=-1 if _reverse else 1
                _ctl.reverse=_reverse
            self.actors[_key].apply_control(_ctl)
            self.manual_actor=_key
            self.control=dict(throttle=th,brake=br,steer=st,reverse=_reverse,actor=_key);return {}
        if action=='release':
            if self.status in ['running','preparing','resetting','stopping']:raise ValueError('请先停止当前任务')
            self.brake_all();self.status='stopped';self.restore();return {}
        if action=='destroy_owned':
            if self.owns_clock:raise ValueError('请先停止任务')
            self.destroy_owned();return {}
        if action=='map':
            if self.owns_clock or self.actors:raise ValueError('请先停止并清理本控制台actor，再切换地图')
            name=msg['name'];available=self.client.get_available_maps();target=next((x for x in available if x.split('/')[-1]==name),None)
            if not target:raise ValueError('服务器未安装此地图')
            self.client.set_timeout(45.);self.world=self.client.load_world(target);self.client.set_timeout(6.)
            return dict(map=name,geometry=extract_map(self.world.get_map()))
        raise ValueError('未知原生操作')
    def destroy_owned(self):
        if self.video:self.video_command(False)
        self.camera_disable()
        if self.collision_sensor and self.collision_sensor.is_alive:self.collision_sensor.stop();self.collision_sensor.destroy()
        self.collision_sensor=None;self.collisions=deque(maxlen=256)
        for a in reversed(list(self.actors.values())):
            if a.is_alive:a.destroy()
        self.actors={};self.specs={};self.agents={};self.routes={};self.route_index={};self.status='ready';self.camera_cache.clear()
    def cleanup(self):
        if self.disconnected:
            if self.video:self.video.release();self.video=None
            return
        self.brake_all();self.restore();self.destroy_owned()


def reader():
    for line in sys.stdin:
        try:
            message = json.loads(line)
            if message.get('action') == 'stop' and message.get('cancel_planning_id'):
                CANCELLED_PLANS.append(message['cancel_planning_id'])
            COMMANDS.put(message)
        except ValueError:pass
    COMMANDS.put(dict(action='shutdown',request_id='eof'))


def main():
    worker=Worker();threading.Thread(target=reader,daemon=True).start()
    def stop(*_):COMMANDS.put(dict(action='shutdown',request_id='signal'))
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    try:
        while not worker.shutdown:
            try:
                msg=COMMANDS.get(timeout=.001 if worker.owns_clock else .04)
                try:result=worker.action(msg);emit(dict(request_id=msg.get('request_id'),ok=True,data=result))
                except Exception as e:emit(dict(request_id=msg.get('request_id'),ok=False,error=str(e)))
            except queue.Empty:pass
            if worker.world and not worker.shutdown and not worker.disconnected:
                if worker.owns_clock or worker.status in ('manual','running','resetting','stopping'):worker.step()
                else:worker.camera_process()
                if worker.owns_clock or time.monotonic()-worker.last_emit>.09:
                    try:emit(dict(type='state',data=worker.sample()));worker.last_emit=time.monotonic()
                    except RuntimeError as e:
                        event(str(e),'error');worker.status='error';worker.disconnected=True;emit(dict(type='disconnected',message=str(e)))
    finally:worker.cleanup()


if __name__=='__main__':main()
