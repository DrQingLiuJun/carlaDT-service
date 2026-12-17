"""Console lifecycle and actual virtual pose/velocity reference for the Rcar1 controller."""
import json
import math
import os
import threading
import time
import http.client
import socket
import urllib.parse
import urllib.request
import uuid
from collections import deque

from .coords import GEOMETRIC_CENTER_FRAME, VEHICLE_CENTER_FORWARD_M, map_to_body_mocap, map_to_mocap, X_SCALE, Y_SIGN


CAR_URLS={'Rcar1':'http://192.168.31.222:8791',
          'Rcar2':'http://192.168.31.223:8791',
          'Rcar3':'http://192.168.31.206:8791', 'Rcar4':'http://192.168.31.26:8791'}
CAR_LABELS={'Rcar1':'Rcar1','Rcar2':'Rcar2','Rcar3':'Rcar3'}
SYNC_INPUT_TIMEOUT = 2.0
# 每辆车跟踪哪一台虚拟车：1 号车跟 ego，2/3 号车跟 CARLA 里的另外两辆车
CAR_SOURCES={'Rcar1':'virtual','Rcar2':'obstacle-1','Rcar3':'obstacle-2','Rcar4':'Rcar4'}


class PhysicalTracker:
    def __init__(self, url=None, car='Rcar1', source=None):
        # 允许按车区分：目标 URL、虚拟车来源、展示名称
        self.car=car
        self.source=source or CAR_SOURCES.get(car,'virtual')
        self.label=CAR_LABELS.get(car,car)
        default=os.environ.get('CARLADT_%s_PID_URL' % car.upper(),CAR_URLS.get(car,'http://192.168.31.222:8791'))
        self.url=(url or (os.environ.get('CARLADT_RCAR1_PID_URL') if car=='Rcar1' else None) or default).rstrip('/')
        self.default_url=self.url
        self.available=True
        self.lock=threading.RLock();self.command_lock=threading.Lock();self.revision=0;self.enabled=False;self.run_id=None;self.phase=None;self.reason='idle'
        self.reference=deque(maxlen=4000);self.target=None;self.received=0.0;self.frame=None
        self.started=0.0;self.health_at=0.0;self.vehicle_status={};self.fault=None;self.final_at=None;self.feedforward_valid=False
        self.status_lock = threading.Lock()
        self.status_sample = None
        self.status_sample_at = 0.0
        self.health_failures = 0
        self.status_missing_since = None
        self.hold_token = None
        self.recovery_issue = None
        self.center_tracking = False
        self._http_lock = threading.Lock()
        self._http_conn = None
        self._http_target = None

    def _close_http(self):
        conn = self._http_conn
        self._http_conn = None
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass

    def request(self, path, data=None):
        if not self.available:
            return {'car': self.car, 'active': False, 'pose_valid': False}
        body = None if data is None else json.dumps(data, allow_nan=False).encode()
        method = 'GET' if body is None else 'POST'
        headers = {'Content-Type': 'application/json', 'Connection': 'keep-alive'}
        parsed = urllib.parse.urlsplit(self.url)
        target = (parsed.scheme, parsed.hostname, parsed.port)
        req_path = (parsed.path.rstrip('/') + path) or '/'
        with self._http_lock:
            if self._http_target != target:
                self._close_http()
                self._http_target = target
            last_exc = None
            for attempt in range(2):
                try:
                    if self._http_conn is None:
                        cls = http.client.HTTPSConnection if parsed.scheme == 'https' else http.client.HTTPConnection
                        self._http_conn = cls(parsed.hostname, parsed.port, timeout=1.0)
                    if self._http_conn.sock is None:
                        self._http_conn.connect()
                        try:
                            self._http_conn.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        except OSError:
                            pass
                    self._http_conn.request(method, req_path, body=body, headers=headers)
                    resp = self._http_conn.getresponse()
                    raw = resp.read()
                    if resp.status >= 400:
                        raise ValueError('HTTP %s: %s' % (resp.status, raw.decode(errors='replace')[:120]))
                    return json.loads(raw)
                except (OSError, http.client.HTTPException, ValueError) as exc:
                    last_exc = exc
                    self._close_http()
                    if isinstance(exc, ValueError) and str(exc).startswith('HTTP 4'):
                        raise
            raise last_exc

    def preflight(self):
        result=self.request('/status')
        if result.get('car')!=self.car or not result.get('pose_valid'):raise ValueError(self.label+'控制器没有新鲜动捕位姿')
        if result.get('dry_run'):raise ValueError(self.label+'控制器处于测试模式，未连接底盘输出')
        return result

    def poll_status(self):
        with self.status_lock:
            if self.status_sample and time.monotonic() - self.status_sample_at < 0.1:
                return self.status_sample
            requested_at = time.time()
            status = self.request('/status')
            self.status_sample_at = time.monotonic()
            self.status_sample = dict(received_at=requested_at, status=status)
            return self.status_sample

    def reserve(self):
        with self.lock:self.revision+=1;return self.revision

    def activate(self, phase, initial_pose=None, ticket=None, hold_token=None, pose_frame=None):
        if phase not in ('running','resetting'):raise ValueError('invalid physical tracking phase')
        with self.lock:
            if ticket is not None and ticket!=self.revision:raise ValueError('启动已被停车操作取消')
            self.enabled=True;self.run_id=uuid.uuid4().hex;self.phase=phase;self.reason='tracking';self.fault=None
            self.reference.clear();self.target=None;self.received=0.0;self.frame=None;self.feedforward_valid=False
            self.started=time.monotonic();self.health_at=self.started;self.final_at=None
            self.health_failures = 0
            self.status_missing_since = None
            self.hold_token = hold_token
            self.recovery_issue = None
            self.center_tracking = pose_frame == GEOMETRIC_CENTER_FRAME
            if initial_pose:
                self.reference.append(self.reference_pose(initial_pose))
            run_id=self.run_id
        try:
            with self.command_lock:
                if not self.enabled:raise ValueError('启动已被停车操作取消')
                status=self.request('/control',dict(action='arm',run_id=run_id))
                if not self.enabled:
                    self.request('/stop',dict(reason='start_cancelled'))
                    raise ValueError('启动已被停车操作取消')
                if not status.get('active') or status.get('run_id')!=run_id:raise ValueError(self.label+'控制器启动确认失败')
                self.vehicle_status=status
        except Exception:
            self.disable('arm_failed');raise

    def disable(self, reason):
        with self.lock:self.enabled=False;self.reason=reason;self.revision+=1

    def stop(self, reason='console_stop'):
        self.disable(reason)
        with self.command_lock:result=self.request('/stop',dict(reason=reason))
        self.vehicle_status=result
        if result.get('active') or abs(result.get('output',{}).get('linear',0))>1e-9:raise ValueError(self.label+'停车确认失败')
        return result

    def reference_pose(self, pose):
        if self.center_tracking:
            return map_to_mocap(pose['x'], pose['y'], pose['yaw'])
        return map_to_body_mocap(pose['x'], pose['y'], pose['yaw'], car=self.car)

    def observe(self, snapshot):
        with self.lock:
            if not self.enabled:return
            status=snapshot.get('status')
            if status in ('disconnected', None):
                return
            if status not in ('running','resetting','completed','ready'):
                self.fault='虚拟车任务已中断：'+str(status);return
            self.fault = None
            pose=snapshot.get('virtual')
            if self.source!='virtual':
                pose=next((o for o in (snapshot.get('obstacles') or []) if o.get('id')==self.source),None)
            if not pose or not all(isinstance(pose.get(k),(int,float)) and math.isfinite(pose[k]) for k in ('x','y','yaw','v')):
                return
            if self.received and snapshot.get('frame') == self.frame:
                return
            x,y,yaw=self.reference_pose(pose)
            speed=abs(pose['v'])/abs(X_SCALE)
            self.target=dict(x=x,y=y,yaw=yaw,speed=speed)
            fields=('forward_speed','yaw_rate')
            self.feedforward_valid=all(isinstance(pose.get(k),(int,float)) and not isinstance(pose.get(k),bool) and math.isfinite(pose[k]) for k in fields)
            if self.feedforward_valid:
                # CARLA m/s -> physical m/s; yaw rates only change handedness, never spatial scale.
                ref_vx = pose['forward_speed']/abs(X_SCALE)
                if self.phase == 'running' and -0.05 < ref_vx < 0.0:
                    ref_vx = 0.0
                self.target.update(ref_vx=ref_vx,ref_vth=pose['yaw_rate']/Y_SIGN,velocity_source='carla_actor')
                lateral_speed = pose.get('lateral_speed')
                if self.center_tracking and isinstance(lateral_speed, (int, float)) and math.isfinite(lateral_speed):
                    self.target['ref_vy'] = lateral_speed / (Y_SIGN * abs(X_SCALE))
                actor_key = 'ego' if self.source == 'virtual' else self.source
                command = (snapshot.get('vehicle_telemetry') or {}).get(actor_key, {})
                requested_speed = command.get('desired_speed_m_s')
                curvature = command.get('steering_curvature')
                if isinstance(requested_speed, (int, float)) and math.isfinite(requested_speed):
                    self.target['command_vx'] = requested_speed / abs(X_SCALE)
                    self.target['launching'] = command.get('launching') is True
                    launch_speed = command.get('launch_speed')
                    if isinstance(launch_speed, (int, float)) and math.isfinite(launch_speed):
                        self.target['launch_speed_m_s'] = launch_speed / abs(X_SCALE)
                    self.target['reference_braking'] = command.get('brake', 0.0) >= 0.35
                if isinstance(curvature, (int, float)) and math.isfinite(curvature):
                    self.target['command_curvature'] = curvature * abs(X_SCALE) / Y_SIGN
            if not self.reference or math.hypot(x-self.reference[-1][0],y-self.reference[-1][1])>.003 or abs(yaw-self.reference[-1][2])>.01:
                self.reference.append((x,y,yaw))
            self.frame=snapshot.get('frame');self.received=time.monotonic()
            final=status in ('completed','ready')
            if final and self.final_at is None:self.final_at=time.monotonic()
            if final and self.feedforward_valid:self.target.update(ref_vx=0.0,ref_vy=0.0,ref_vth=0.0,command_vx=0.0,command_curvature=0.0)

    def packet(self):
        with self.lock:
            age=time.monotonic()-self.received if self.received else 999.0
            return dict(car=self.car,enabled=self.enabled,run_id=self.run_id,valid=self.enabled and not self.fault and self.target is not None and age<SYNC_INPUT_TIMEOUT,hold=self.hold_token,
                        reason=self.reason,phase=self.phase,direction=-1 if (self.phase=='resetting' or (self.target and (self.target.get('command_vx', 0.0) < -0.005 or self.target.get('ref_vx', 0.0) < -0.015))) else 1,
                        target=self.target,reference=list(self.reference)[-16:],frame=self.frame,virtual_age=age,
                        final=self.final_at is not None,feedforward_version=1 if self.feedforward_valid else 0,
                        pose_frame=GEOMETRIC_CENTER_FRAME if self.center_tracking else 'mocap_rigid_body_center',
                        mocap_center_forward_m=VEHICLE_CENTER_FORWARD_M.get(self.car, 0.0) if self.center_tracking else 0.0)

    def initial_pose(self, snapshot):
        if self.source=='virtual':return snapshot.get('virtual')
        return next((o for o in (snapshot.get('obstacles') or []) if o.get('id')==self.source),None)

    def check(self):
        if not self.enabled:return None
        now=time.monotonic()
        if self.fault:return self.fault
        if self.final_at and not self.hold_token and now-self.final_at>16.:return self.label+'终点跟踪超时'
        if now-self.health_at<0.35:return None
        self.health_at=now
        run_id = self.run_id
        try:
            sample = self.poll_status()
        except (OSError, ValueError):
            if not self.enabled or self.run_id != run_id:
                return None
            self.health_failures += 1
            if self.status_missing_since is None:
                self.status_missing_since = now
            if time.monotonic() - self.status_missing_since >= SYNC_INPUT_TIMEOUT:
                self.recovery_issue = self.label + '控制器暂不可达'
            return None
        if not self.enabled or self.run_id != run_id:
            return None
        self.health_failures = 0
        self.status_missing_since = None
        result = sample['status']
        self.vehicle_status = result
        if result.get('run_id')!=run_id or result.get('fault') or not result.get('active'):
            return self.label+'控制器停止：'+str(result.get('reason'))
        self.recovery_issue = None
        if result.get('recovery_required') or (result.get('pose_age') is not None and result['pose_age'] >= SYNC_INPUT_TIMEOUT):
            self.recovery_issue = self.label + '等待动捕或虚拟目标恢复'
        elif now-self.started>3.0 and (not self.received or now-self.received>=SYNC_INPUT_TIMEOUT):
            self.recovery_issue = self.label + '虚拟车遥测超时'
        if self.final_at and result.get('reached') and not self.hold_token:
            try:
                self.stop('tracking_completed')
            except (OSError, ValueError) as exc:
                return self.label + '终点停车确认失败：' + str(exc)
        return None

    def set_hold(self, token):
        with self.lock:
            self.hold_token = token
            if token is None and self.final_at is not None:
                self.final_at = time.monotonic()

    def can_resume(self, token):
        status = self.vehicle_status
        return (self.health_failures == 0 and time.monotonic()-self.status_sample_at < .8
                and status.get('hold_ack') == token and status.get('pose_valid') and status.get('target_valid')
                and status.get('active') and status.get('run_id') == self.run_id and not status.get('fault')
                and status.get('reason') == 'fleet_hold' and abs(status.get('measured_speed', 0.)) < .025)

    def confirm_start(self, ticket, token):
        if not self.enabled or self.revision != ticket or self.hold_token != token:
            raise ValueError(self.label + ' 启动已取消')
        try:
            self.vehicle_status = self.poll_status()['status']
        except (OSError, ValueError):
            return False
        return self.can_resume(token)

    def status(self):
        return dict(enabled=self.enabled,car=self.car,phase=self.phase,run_id=self.run_id,reason=self.reason,vehicle=self.vehicle_status)
