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
try:from backend.native_map import extract_map
except ModuleNotFoundError:from native_map import extract_map
try:from backend.navigation_limits import corner_speed_kmh,following_limit,synchronized_launch_limit
except ModuleNotFoundError:from navigation_limits import corner_speed_kmh,following_limit,synchronized_launch_limit
try:from backend.trajectory_control import tracking_steer,terminal_state,plan_body_route
except ModuleNotFoundError:from trajectory_control import tracking_steer,terminal_state,plan_body_route
try:from backend.lane_route import resolve_goal
except ModuleNotFoundError:from lane_route import resolve_goal
try:from backend.maneuver_route import Roadmap,gears
except ModuleNotFoundError:from maneuver_route import Roadmap,gears
try:from backend.planning_map import load_region,validate_swept_region
except ModuleNotFoundError:from planning_map import load_region,validate_swept_region
try:from backend.traffic_rules import LaneRules,load_rules
except ModuleNotFoundError:from traffic_rules import LaneRules,load_rules
try:from backend.route_mode import uses_lane_centerline
except ModuleNotFoundError:from route_mode import uses_lane_centerline
try:from backend.conflict_decision import ConflictDecision
except ModuleNotFoundError:from conflict_decision import ConflictDecision

ROOT=Path(__file__).resolve().parents[1];RUNTIME=ROOT/'runtime';RUNTIME.mkdir(exist_ok=True)
COMMANDS=queue.Queue();OUTPUT_LOCK=threading.Lock()
def emit(message):
    with OUTPUT_LOCK:print(json.dumps(message,allow_nan=False),flush=True)
def event(message,level='info'):emit(dict(type='event',message=message,level=level,timestamp=time.time()))
def wrap(v):return (v+math.pi)%(2*math.pi)-math.pi


def car_name(actor_id):
    return {'ego': 'Rcar1', 'obstacle-1': 'Rcar2', 'obstacle-2': 'Rcar3'}.get(actor_id, actor_id)


def velocity(a):
    v=a.get_velocity();return math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)
def pose(a):
    tf=a.get_transform();v=a.get_velocity();yaw=math.radians(tf.rotation.yaw);angular=a.get_angular_velocity()
    return dict(x=tf.location.x,y=tf.location.y,yaw=yaw,v=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z),forward_speed=v.x*math.cos(yaw)+v.y*math.sin(yaw),yaw_rate=math.radians(angular.z),length=2*a.bounding_box.extent.x,width=2*a.bounding_box.extent.y)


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
        loc = actor.get_location()
        yaw = math.radians(actor.get_transform().rotation.yaw)
        goal_x, goal_y = path[-1][:2]
        goal_yaw = math.radians(path[-1][2]) if len(path[-1]) > 2 else yaw
        remain = math.hypot(goal_x - loc.x, goal_y - loc.y)
        heading_error = wrap(goal_yaw - yaw)
        i = self.replay_i.get(key, 0)

        while i < len(path) - 1 and math.hypot(path[i][0] - loc.x, path[i][1] - loc.y) < 0.8:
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
                actor.set_transform(carla.Transform(carla.Location(x=goal_x,y=goal_y,z=loc.z),carla.Rotation(yaw=math.degrees(goal_yaw))))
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

        dx, dy = tgt[0] - loc.x, tgt[1] - loc.y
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

    def tune_steering(self, actor):
        """Expose inner-wheel Ackermann authority and full low-speed steering."""
        physics = actor.get_physics_control()
        wheels = list(physics.wheels)
        for wheel in wheels:
            if wheel.max_steer_angle > 0.0:
                wheel.max_steer_angle = max(wheel.max_steer_angle, 65.0)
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

    def prepare_agents(self, reset=False):
        from agents.navigation.basic_agent import BasicAgent
        from agents.navigation.local_planner import LocalPlanner, RoadOption
        try:
            from backend.kinematic_route import plan_on_map
        except ModuleNotFoundError:
            from kinematic_route import plan_on_map

        class TrajectoryTracker(LocalPlanner):
            def run_step(self, debug=False):
                location = self._vehicle.get_location()
                lookahead = self._base_min_distance + 0.5 * velocity(self._vehicle)
                # Keep the final target until Worker verifies both pose and stop.
                while len(self._waypoints_queue) > 1:
                    waypoint, _ = self._waypoints_queue[0]
                    if location.distance(waypoint.transform.location) >= lookahead:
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

        self.agents, self.routes, self.route_index, self.trajectories = {}, {}, {}, {}
        self.navigation_samples, self.rear_samples, self.rear_offsets, self.track_widths, self.arrival_latched = {}, {}, {}, {}, set()
        self.planned_goals = {}
        self.planned_starts, self.route_gears, self.route_cusps, self.route_segments = {}, {}, {}, {}
        _plan_t0 = time.monotonic()
        road_map = self.world.get_map()
        planning_surface,planning_revision=load_region(RUNTIME,road_map)
        traffic_settings=load_rules(ROOT)
        self.virtual_throttle_limit=max(.05,min(.75,traffic_settings.get('conflict',{}).get('max_virtual_throttle',.22)))
        self.traffic_route_audits={}
        self.actor_target_speeds={}
        self.first_motion={}
        self.intersection_decision=None
        self.last_conflict_event=None
        self.last_conflict_time=None
        _alg = self.config.get('algorithms') or {}
        _sel = (_alg.get('selection') or {}).get('planning') or 'hybrid_astar'
        _vals = (_alg.get('values') or {}).get(_sel) or {}
        _planner = _sel
        if _vals.get('plan_budget') is not None:
            os.environ['CARLADT_PLAN_BUDGET'] = str(_vals['plan_budget'])
        if _vals.get('plan_tries') is not None:
            os.environ['CARLADT_PLAN_TRIES'] = str(int(_vals['plan_tries']))
        event('规划算法：%s' % ('A*' if _planner == 'astar' else '混合 A*'))
        for key, actor in self.actors.items():
            if not actor.is_alive:
                continue
            spec = self.specs[key]
            requested_speed = self.config['speed_kmh'] if spec['role'] == 'ego' else spec['speed_kmh']
            if not reset and (spec.get('behavior') == 'stationary' or requested_speed <= 0.0):
                self.agents[key] = None
                continue
            goal = ((spec['x'], spec['y'], spec['yaw']) if reset else
                    (spec['goal_x'], spec['goal_y'], spec.get('goal_yaw', 90)))
            tf = actor.get_transform()
            loc = tf.location
            start = loc.x, loc.y, tf.rotation.yaw
            if (math.hypot(start[0]-goal[0], start[1]-goal[1]) < self.config['arrival_distance']
                    and abs(wrap(math.radians(start[2]-goal[2]))) < math.radians(10)):
                self.agents[key] = None
                continue
            use_lane_route = uses_lane_centerline(self.config.get('mode'))
            physics = self.tune_steering(actor) if key == 'ego' or use_lane_route else actor.get_physics_control()
            wheels = physics.wheels
            steering_curve = [(p.x, p.y) for p in physics.steering_curve[:8]]
            steer = max((wheel.max_steer_angle for wheel in wheels), default=0.0)
            direction = tf.get_forward_vector()
            axle = [(wheel.position.x * direction.x + wheel.position.y * direction.y) / 100
                    for wheel in wheels]
            wheelbase = max(axle) - min(axle) if axle else 0.0
            right = tf.get_right_vector()
            lateral_positions = [(wheel.position.x * right.x + wheel.position.y * right.y) / 100.0 for wheel in wheels]
            track_width = max(lateral_positions) - min(lateral_positions)
            if not 0.5 <= wheelbase <= 12 or not 0 < steer < 90:
                raise ValueError(car_name(key) + ' 无法读取有效的轴距和前轮转角')
            target = carla.Location(x=goal[0], y=goal[1], z=loc.z)
            try:
                def locate_driving(x, y):
                    return road_map.get_waypoint(carla.Location(x=x, y=y, z=loc.z), project_to_road=False)

                bounds = actor.bounding_box.extent
                # Leave actuator authority for tracking; full-lock paths have
                # no nonzero speed at which the steering curve can follow them.
                planning_steer = min(43.0, steer - 2.0)
                rear_offset = loc.x * direction.x + loc.y * direction.y - min(axle)
                rear_offset = max(0.0, min(wheelbase, rear_offset))
                if use_lane_route:
                    rules=LaneRules(road_map,road_map.get_waypoint(loc),traffic_settings,start,goal)
                    roadmap = Roadmap(road_map, locate_driving, road_map.get_waypoint(loc), wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset,planning_surface=planning_surface,region_revision=planning_revision,traffic_rules=rules)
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
                        try:from backend.lane_route import plan_lane_route
                        except ModuleNotFoundError:from lane_route import plan_lane_route
                        def body_free(x,y,yaw):
                            return roadmap.exact(x,y,yaw) and rules.allows_heading(x,y,yaw)
                        if rules.reference(*start[:2]) is None and rules.reference(*goal[:2]) is None and math.hypot(goal[0]-start[0],goal[1]-start[1])<12.:
                            samples,rear_samples=roadmap.plan(start,goal,time_budget=8.)
                            route_method='local_unmarked_hybrid'
                        else:
                            samples, rear_samples = plan_lane_route(road_map, locate_driving, road_map.get_waypoint(loc), start, goal, wheelbase, planning_steer, 2 * bounds.y, 2 * bounds.x, rear_offset, time_budget=12.0,body_free=body_free,lane_rules=rules)
                            route_method='lane_centerline'
                        if planning_surface is not None:
                            validate_swept_region(samples,planning_surface,2*bounds.y,2*bounds.x)
                        rules.validate(samples)
                    except ValueError:
                        samples, rear_samples = roadmap.plan(start, goal, time_budget=25.0)
                        route_method='directed_roadmap_hybrid'
                    self.traffic_route_audits[key]=dict(rules.validate(samples),method=route_method)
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
                    samples = plan_on_map(road_map, locate_driving, road_map.get_waypoint(loc), road_map.get_waypoint(target), start, goal, wheelbase, safe_steer, 2 * bounds.y, 2 * bounds.x, planner=_planner)
                    rear_samples, rear_offset = samples, 0.0
                if planning_surface is not None:
                    validate_swept_region(samples,planning_surface,2*bounds.y,2*bounds.x)
            except ValueError as error:
                raise ValueError(car_name(key) + '：' + str(error)) from error
            speed = (self.config['return_speed_kmh'] if reset else
                     self.config['speed_kmh'] if spec['role'] == 'ego' else spec['speed_kmh'])
            if actor.type_id == 'vehicle.haut.car':
                speed = min(speed, 25.0)
            options = {'base_min_distance': 0.4, 'max_steering': 1.0, 'max_brake': 1.0, 'ignore_vehicles': True, 'dt': self.config.get('dt', .05)}
            pairs = [(ReferenceWaypoint(wp, x, y, yaw), RoadOption.LANEFOLLOW)
                     for x, y, yaw, _, wp in samples]
            # 不再构造 BasicAgent：它会为整张地图建一次 GlobalRoutePlanner 路由图，
            # 而这份路由图随后就被替换掉，纯属白算十几秒。
            # 这里只保留本项目实际使用的 TrajectoryTracker。
            agent = TrajectoryAgent(actor, pairs, speed, options)
            try:
                open('/tmp/plan_detail.txt','a').write(
                    '%s 轴距=%.2f 转角=%.1f 车身=%.2fx%.2f\n' % (key, wheelbase, steer, 2*bounds.x, 2*bounds.y))
            except Exception:
                pass
            self.agents[key] = agent
            self.routes[key] = [(row[0], row[1]) for row in samples]
            self.navigation_samples[key] = samples
            self.rear_samples[key], self.rear_offsets[key] = rear_samples, rear_offset
            self.track_widths[key] = track_width
            directions = gears(rear_samples)
            self.route_gears[key] = directions
            self.route_cusps[key] = [index for index in range(1, len(directions)) if directions[index] != directions[index - 1]] + [len(directions) - 1]
            self.route_segments[key] = 0
            self.trajectories[key] = speed, [row[3] for row in samples], wheelbase, steer, steering_curve
            self.route_index[key] = 0
        if self.config.get('mode')=='virtual' and 'ego' in self.navigation_samples:
            trajectories={}
            for key,actor in self.actors.items():
                if not actor.is_alive:
                    continue
                tf=actor.get_transform()
                rows=self.navigation_samples.get(key) or [(tf.location.x,tf.location.y,tf.rotation.yaw,0.,None)]
                bounds=actor.bounding_box.extent
                cruise=self.trajectories[key][0]/3.6 if key in self.trajectories else 0.
                trajectories[key]=dict(rows=rows,cruise=cruise,length=2*bounds.x,width=2*bounds.y,stationary=self.agents.get(key) is None)
            self.intersection_decision=ConflictDecision(trajectories,traffic_settings.get('conflict'))
        # Apply only the reported virtual start corrections after all three
        # routes pass, while cars are stationary and physical mode is disabled.
        if self.config.get('mode') == 'virtual':
            for key, planned in self.planned_starts.items():
                if math.hypot(planned['actual'][0] - planned['requested'][0], planned['actual'][1] - planned['requested'][1]) > 1e-6:
                    tf = self.actors[key].get_transform()
                    tf.location.x, tf.location.y = planned['actual'][:2]
                    self.actors[key].set_transform(tf)
        try:
            event('轨迹规划完成，共 %d 台车，耗时 %.1f 秒' % (len(self.agents), time.monotonic()-_plan_t0))
        except Exception:
            pass

    def start(self,config,actors):
        self.require_world()
        if config.get('mode') not in ('virtual','synchronized'):raise ValueError('此任务需要虚拟车或虚实同步模式')
        if config.get('algorithm')!='navigation':raise ValueError('旧独立虚拟模型已废除，请使用 CARLA 路线导航')
        if self.status in ['running','resetting','stopping','manual','preparing']:raise ValueError('已有任务或驾驶控制正在运行')
        self.config=config
        for sp in actors:
            if sp['id'] in self.specs:self.specs[sp['id']]=sp
        if not self.actors:
            for spec in actors:self.spawn(spec)
            for _ in range(8):self.world.wait_for_tick(2.)
        _t0=time.monotonic()
        self.prepare_agents(False);_t1=time.monotonic()
        self.claim();_t2=time.monotonic()
        self.trace={};self.replay={};self.replay_i={};self.replay_best={};self.replay_stuck={};self.run_start_poses={};self.run_start_transforms={}
        for _k,_a in self.actors.items():
            if _a.is_alive:
                _tf=_a.get_transform();_pose=(_tf.location.x,_tf.location.y,_tf.rotation.yaw)
                self.trace[_k]=[_pose];self.run_start_poses[_k]=_pose;self.run_start_transforms[_k]=_tf
        self.collisions=deque(maxlen=256);self.epoch=self.world.get_snapshot().timestamp.elapsed_seconds
        try:
            open('/tmp/start_timing.txt','a').write('规划 %.2f 秒 / 时钟 %.2f 秒 / 合计 %.2f 秒\n' % (_t1-_t0,_t2-_t1,time.monotonic()-_t0))
        except Exception:pass
        event('启动耗时分解：规划 %.1f 秒 / 时钟 %.1f 秒' % (_t1-_t0,_t2-_t1))
        self.status='running';event('CARLA 虚拟车路线导航已启动');return dict(status=self.status)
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
            distance=math.hypot(target[0]-tf.location.x,target[1]-tf.location.y)
            count=max(2,int(distance/0.3))
            yaw_delta=math.degrees(wrap(math.radians(target[2]-tf.rotation.yaw)))
            self.replay[key]=[(tf.location.x+(target[0]-tf.location.x)*i/count,
                               tf.location.y+(target[1]-tf.location.y)*i/count,
                               tf.rotation.yaw+yaw_delta*i/count) for i in range(count+1)]
        self.trace={}
        self.replay_i={key:0 for key in self.replay};self.replay_stuck={};self.replay_best={}
        event('复位：按记录轨迹倒序回放并校准起点位置与航向，共 %d 台车' % len(self.replay))
        self.status='resetting';self.epoch=self.world.get_snapshot().timestamp.elapsed_seconds
        return dict(status=self.status)
    def request_stop(self):
        if self.owns_clock:self.status='stopping';self.brake_steps=0
        else:self.status='stopped';self.brake_all()
        return dict(status=self.status)
    def brake_all(self):
        for a in self.actors.values():
            if a.is_alive:a.apply_control(carla.VehicleControl(brake=1.))
        self.control.update(throttle=0.,brake=1.,steer=0.)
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
                _t=_a.get_transform();_tr=trace.setdefault(_k,[])
                if not _tr or math.hypot(_t.location.x-_tr[-1][0],_t.location.y-_tr[-1][1])>0.15:
                    _tr.append((_t.location.x,_t.location.y,_t.rotation.yaw))
                    if len(_tr)>40000:_tr.pop(0)
        ego=self.actors.get('ego');p=pose(ego) if ego and ego.is_alive else None
        for key,a in self.actors.items():
            if not a.is_alive:raise ValueError('受控actor已被外部程序删除')
            sp=self.specs[key];is_ego=key=='ego'
            if resetting:
                if key in self.replay:arrived.append(self.replay_step(key,a,is_ego))
                else:a.apply_control(carla.VehicleControl(brake=1.));arrived.append(False)
                continue
            planned_goal = self.__dict__.get('planned_goals', {}).get(key, {}).get('actual')
            goal = planned_goal[:2] if planned_goal else (sp['goal_x'], sp['goal_y'])
            distance=math.hypot(a.get_location().x-goal[0],a.get_location().y-goal[1]);agent=self.agents.get(key)
            requested_speed=self.config['speed_kmh'] if is_ego else sp['speed_kmh']
            park=sp.get('behavior')=='stationary' or requested_speed<=0.0
            desired_yaw = planned_goal[2] if planned_goal else sp.get('goal_yaw', 90)
            heading_error=wrap(math.radians(desired_yaw-a.get_transform().rotation.yaw))
            reached=distance<self.config['arrival_distance'] and abs(heading_error)<math.radians(10)
            if park or key in self.arrival_latched or agent is None:
                try:
                    open('/tmp/brake_reason.txt','a').write('%s park=%s reached=%s agent_none=%s dist=%.1f arr=%.1f goal=(%.1f,%.1f) loc=(%.1f,%.1f)\n' % (key,park,reached,agent is None,distance,self.config['arrival_distance'],goal[0],goal[1],a.get_location().x,a.get_location().y))
                except Exception:pass
                a.apply_control(carla.VehicleControl(brake=1.))
                arrived.append(park or velocity(a) < .1)
                continue
            path = self.routes[key]
            cruise, curvature, wheelbase, steer, steering_curve = self.trajectories[key]
            road_limit = a.get_speed_limit()
            if road_limit > 0:
                cruise = min(cruise, road_limit)
            index = self.route_index[key]
            loc = a.get_location()
            segment = self.route_segments[key]
            segment_end = self.route_cusps[key][segment]
            direction = self.route_gears[key][max(0, segment_end - 1)]
            index = min(range(index, min(segment_end + 1, index + 40)),
                        key=lambda i: math.hypot(path[i][0]-loc.x, path[i][1]-loc.y))
            self.route_index[key] = index
            samples = self.navigation_samples[key]
            cusp_distance = math.hypot(path[segment_end][0] - loc.x, path[segment_end][1] - loc.y)
            cusp_remaining = sum(math.hypot(b[0] - c[0], b[1] - c[1]) for c, b in zip(path[index:segment_end], path[index + 1:segment_end + 1]))
            changing_gear = segment < len(self.route_cusps[key]) - 1
            if changing_gear and cusp_distance < .14:
                a.apply_control(carla.VehicleControl(brake=1.0, reverse=direction < 0))
                if velocity(a) < .06:
                    self.route_segments[key] += 1
                    self.route_index[key] = segment_end
                    event(car_name(key) + ' 换挡点已停车，切换' + ('倒挡' if self.route_gears[key][segment_end] < 0 else '前进挡'))
                arrived.append(False)
                continue
            terminal = terminal_state(loc.x, loc.y, math.radians(a.get_transform().rotation.yaw), velocity(a), (goal[0], goal[1], desired_yaw), samples, index, self.config['arrival_distance'])
            if direction < 0:
                terminal['stop'] = terminal['distance'] < .09 or (index >= len(path) - 2 and terminal['distance'] < .25)
                terminal['speed_limit'] = 3.6 * math.sqrt(1.2 * max(0.0, terminal['distance'] - .04))
            if terminal['stop']:
                self.arrival_latched.add(key)
                a.apply_control(carla.VehicleControl(brake=1.0))
                arrived.append(velocity(a) < .1)
                if not terminal['accurate']:
                    event(car_name(key) + ' 已触发终点停车保护，位置误差 %.2f m，航向误差 %.1f°' % (terminal['distance'], math.degrees(terminal['heading_error'])), 'warning')
                continue
            peak = max(abs(k) for k in curvature[index:index + 40])
            corner_speed = corner_speed_kmh(peak,wheelbase,steer,steering_curve)
            stopping_speed = terminal['speed_limit']
            if changing_gear:
                stopping_speed = min(stopping_speed, 3.6 * math.sqrt(1.2 * max(0.0, cusp_remaining - .04)))
            target_speed=min(cruise,corner_speed,stopping_speed)
            reservation_stop=False
            if not is_ego and self.__dict__.get('intersection_decision'):
                observations={name:pose(actor) for name,actor in self.actors.items() if actor.is_alive}
                reserved_speed=self.intersection_decision.reservation_limit(key,observations)
                if reserved_speed is not None:
                    target_speed=min(target_speed,reserved_speed)
                    reservation_stop=target_speed<.05
            decision=None
            if is_ego and self.__dict__.get('intersection_decision'):
                observations={name:pose(actor) for name,actor in self.actors.items() if actor.is_alive}
                allowed=min(corner_speed,stopping_speed,road_limit if road_limit>0 else math.inf)
                decision_time=self.world.get_snapshot().timestamp.elapsed_seconds
                decision_dt=self.config.get('dt',.05) if self.last_conflict_time is None else max(.001,min(.2,decision_time-self.last_conflict_time))
                self.last_conflict_time=decision_time
                decision=self.intersection_decision.update(observations,cruise,allowed,decision_dt)
                target_speed=decision['target_speed_kmh']
                signature=decision['state'],decision['waiting_for']
                if signature!=self.last_conflict_event:
                    label={'accelerate':'留足时距，加速通过','crossing':'正在通过冲突区','yield':'提前减速让行','waiting':'停车等待','blocked':'冲突区被停车占用','cruise':'冲突解除，恢复巡航'}[decision['state']]
                    event('Rcar1 决策：'+label+(' · '+car_name(decision['waiting_for']) if decision['waiting_for'] else ''))
                    self.last_conflict_event=signature
            traffic=[pose(b) for b in self.world.get_actors().filter('vehicle.*') if b.id!=a.id and b.is_alive] if self.world else []
            target_speed,emergency=following_limit(pose(a),path,index,traffic,target_speed,self.config.get('min_gap',.8))
            self.actor_target_speeds[key]=direction*target_speed/3.6
            agent.set_target_speed(target_speed)
            u = agent.run_step()
            if direction < 0:
                error = target_speed / 3.6 - velocity(a)
                u.throttle = max(0.0, min(.5, .18 + .45 * error)) if target_speed > .05 and error > -.05 else 0.0
                u.brake = min(1.0, max(0.0, -error * 1.5)) if error < -.05 else 0.0
                u.reverse, u.manual_gear_shift, u.gear = True, True, -1
            else:
                u.reverse, u.manual_gear_shift = False, False
                if self.config.get('mode')=='virtual':
                    u.throttle=min(u.throttle,self.__dict__.get('virtual_throttle_limit',.22))
            if self.config.get('mode') == 'synchronized':
                elapsed = self.world.get_snapshot().timestamp.elapsed_seconds
                limit, first_motion = synchronized_launch_limit(elapsed, velocity(a) * 3.6, target_speed, self.first_motion.get(key), self.virtual_throttle_limit)
                self.first_motion[key] = first_motion
                u.throttle = min(u.throttle, limit)
            yaw = math.radians(a.get_transform().rotation.yaw)
            offset = self.rear_offsets[key]
            if is_ego or self.config.get('mode') == 'virtual':
                u.steer, tracking = tracking_steer(loc.x - offset * math.cos(yaw), loc.y - offset * math.sin(yaw), yaw, velocity(a), self.rear_samples[key], index, wheelbase, steer, steering_curve, previous=a.get_control().steer, dt=self.config.get('dt', .05), track_width=self.track_widths[key], direction=direction)
            if emergency:u.throttle=0.;u.brake=1.
            if decision and decision['state'] in ('yield','waiting','blocked') and target_speed<.05:
                u.throttle=0.
                u.brake=1.
            if reservation_stop:
                u.throttle=0.
                u.brake=1.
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
        def receive(image):
            try:self.camera_queue.put_nowait(image)
            except queue.Full:
                try:self.camera_queue.get_nowait()
                except queue.Empty:pass
                try:self.camera_queue.put_nowait(image)
                except queue.Full:pass
        self.camera.listen(receive);event('RGB相机已启用')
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
            if self.status in ['running','resetting']:self.navigation_step()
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
            stopped=key in self.__dict__.get('arrival_latched',set()) or self.status not in ('running','resetting') or self.specs.get(key,{}).get('behavior')=='stationary'
            desired=0. if stopped else self.__dict__.get('actor_target_speeds',{}).get(key)
            reference=None
            steering=None
            if path:
                reference=dict(x=path[index][0],y=path[index][1],yaw=math.radians(path[index][2]),v=desired,forward_speed=desired,yaw_rate=desired*path[index][3] if desired is not None else None)
            profile=self.__dict__.get('trajectories',{}).get(key)
            if profile:
                _,_,wheelbase,max_steer,curve=profile
                try:from backend.trajectory_control import steering_scale
                except ModuleNotFoundError:from trajectory_control import steering_scale
                inner=math.radians(max_steer)*steering_scale(velocity(actor)*3.6,curve)*control.steer
                track=self.__dict__.get('track_widths',{}).get(key,0.)
                tangent=math.tan(abs(inner))
                curvature=tangent/(wheelbase+track*tangent/2.)
                steering=math.copysign(math.atan(wheelbase*curvature),inner)
            telemetry[key]=dict(reference=reference,desired_speed_m_s=desired,throttle=control.throttle,brake=control.brake,steer=control.steer,steering_command_rad=steering)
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
        if action=='start':return self.start(msg['config'],msg['actors'])
        if action=='reset':return self.reset(msg['config'],msg['actors'])
        if action=='stop':return self.request_stop()
        if action=='camera':self.camera_enable(msg.get('view','follow'),msg.get('actor'));return dict(view=self.camera_view,actor=getattr(self,'camera_actor',None) or self.any_actor())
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
        if self.camera and self.camera.is_alive:self.camera.stop();self.camera.destroy()
        if self.collision_sensor and self.collision_sensor.is_alive:self.collision_sensor.stop();self.collision_sensor.destroy()
        self.collision_sensor=None;self.collisions=deque(maxlen=256)
        self.camera=None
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
        try:COMMANDS.put(json.loads(line))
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
