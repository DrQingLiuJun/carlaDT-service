"""Console lifecycle and actual virtual pose/velocity reference for the Rcar1 controller."""
import json
import math
import os
import threading
import time
import urllib.request
import uuid
from collections import deque

from .coords import map_to_body_mocap, X_SCALE, Y_SIGN


CAR_URLS={'Rcar1':'http://192.168.31.222:8791',
          'Rcar2':'http://192.168.31.223:8791',
          'Rcar3':'http://192.168.31.206:8791'}
CAR_LABELS={'Rcar1':'Rcar1','Rcar2':'Rcar2','Rcar3':'Rcar3'}
# 每辆车跟踪哪一台虚拟车：1 号车跟 ego，2/3 号车跟 CARLA 里的另外两辆车
CAR_SOURCES={'Rcar1':'virtual','Rcar2':'obstacle-1','Rcar3':'obstacle-2'}


class PhysicalTracker:
    def __init__(self, url=None, car='Rcar1', source=None):
        # 允许按车区分：目标 URL、虚拟车来源、展示名称
        self.car=car
        self.source=source or CAR_SOURCES.get(car,'virtual')
        self.label=CAR_LABELS.get(car,car)
        default=os.environ.get('CARLADT_%s_PID_URL' % car.upper(),CAR_URLS.get(car,'http://192.168.31.222:8791'))
        self.url=(url or (os.environ.get('CARLADT_RCAR1_PID_URL') if car=='Rcar1' else None) or default).rstrip('/')
        self.lock=threading.RLock();self.command_lock=threading.Lock();self.revision=0;self.enabled=False;self.run_id=None;self.phase=None;self.reason='idle'
        self.reference=deque(maxlen=4000);self.target=None;self.received=0.0;self.frame=None
        self.started=0.0;self.health_at=0.0;self.vehicle_status={};self.fault=None;self.final_at=None;self.feedforward_valid=False
        self.status_lock = threading.Lock()
        self.status_sample = None
        self.status_sample_at = 0.0
        self.health_failures = 0

    def request(self, path, data=None):
        body=None if data is None else json.dumps(data,allow_nan=False).encode()
        request=urllib.request.Request(self.url+path,data=body,headers={'Content-Type':'application/json'})
        with urllib.request.urlopen(request,timeout=0.5) as response:return json.load(response)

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

    def activate(self, phase, initial_pose=None, ticket=None):
        if phase not in ('running','resetting'):raise ValueError('invalid physical tracking phase')
        with self.lock:
            if ticket is not None and ticket!=self.revision:raise ValueError('启动已被停车操作取消')
            self.enabled=True;self.run_id=uuid.uuid4().hex;self.phase=phase;self.reason='tracking';self.fault=None
            self.reference.clear();self.target=None;self.received=0.0;self.frame=None;self.feedforward_valid=False
            self.started=time.monotonic();self.health_at=self.started;self.final_at=None
            self.health_failures = 0
            if initial_pose:
                x,y,yaw=map_to_body_mocap(initial_pose['x'],initial_pose['y'],initial_pose['yaw'],car=self.car)
                self.reference.append((x,y,yaw))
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

    def observe(self, snapshot):
        with self.lock:
            if not self.enabled:return
            pose=snapshot.get('virtual')
            if self.source!='virtual':
                pose=next((o for o in (snapshot.get('obstacles') or []) if o.get('id')==self.source),None)
            if not pose or not all(isinstance(pose.get(k),(int,float)) and math.isfinite(pose[k]) for k in ('x','y','yaw','v')):
                self.fault='虚拟车位姿无效';return
            status=snapshot.get('status')
            if status not in ('running','resetting','completed','ready'):
                self.fault='虚拟车任务已中断：'+str(status);return
            x,y,yaw=map_to_body_mocap(pose['x'],pose['y'],pose['yaw'],car=self.car)
            speed=abs(pose['v'])/abs(X_SCALE)
            self.target=dict(x=x,y=y,yaw=yaw,speed=speed)
            fields=('forward_speed','yaw_rate')
            self.feedforward_valid=all(isinstance(pose.get(k),(int,float)) and not isinstance(pose.get(k),bool) and math.isfinite(pose[k]) for k in fields)
            if self.feedforward_valid:
                # CARLA m/s -> physical m/s; yaw rates only change handedness, never spatial scale.
                self.target.update(ref_vx=pose['forward_speed']/abs(X_SCALE),ref_vth=pose['yaw_rate']/Y_SIGN,velocity_source='carla_actor')
            if not self.reference or math.hypot(x-self.reference[-1][0],y-self.reference[-1][1])>.003 or abs(yaw-self.reference[-1][2])>.01:
                self.reference.append((x,y,yaw))
            self.frame=snapshot.get('frame');self.received=time.monotonic()
            final=status in ('completed','ready')
            if final and self.final_at is None:self.final_at=time.monotonic()
            if final and self.feedforward_valid:self.target.update(ref_vx=0.0,ref_vth=0.0)

    def packet(self):
        with self.lock:
            age=time.monotonic()-self.received if self.received else 999.0
            return dict(car=self.car,enabled=self.enabled,run_id=self.run_id,valid=self.enabled and self.target is not None and age<1.0,
                        reason=self.reason,phase=self.phase,direction=-1 if self.phase=='resetting' else 1,
                        target=self.target,reference=list(self.reference)[-1200:],frame=self.frame,virtual_age=age,
                        final=self.final_at is not None,feedforward_version=1 if self.feedforward_valid else 0)

    def initial_pose(self, snapshot):
        if self.source=='virtual':return snapshot.get('virtual')
        return next((o for o in (snapshot.get('obstacles') or []) if o.get('id')==self.source),None)

    def check(self):
        if not self.enabled:return None
        now=time.monotonic()
        if self.fault:return self.fault
        if now-self.started>3.0 and (not self.received or now-self.received>1.2):return '虚拟车遥测超时'
        if self.final_at and now-self.final_at>16.:return self.label+'终点跟踪超时'
        if now-self.health_at<0.35:return None
        self.health_at=now
        run_id = self.run_id
        try:
            sample = self.poll_status()
        except (OSError, ValueError):
            if not self.enabled or self.run_id != run_id:
                return None
            self.health_failures += 1
            if self.health_failures >= 3:
                return self.label + '控制器连接中断（连续 3 次状态查询失败）'
            return None
        if not self.enabled or self.run_id != run_id:
            return None
        self.health_failures = 0
        result = sample['status']
        self.vehicle_status = result
        if result.get('run_id')!=run_id or result.get('fault') or not result.get('active'):
            return self.label+'控制器停止：'+str(result.get('reason'))
        if self.final_at and result.get('reached'):
            try:
                self.stop('tracking_completed')
            except (OSError, ValueError) as exc:
                return self.label + '终点停车确认失败：' + str(exc)
        return None

    def status(self):
        return dict(enabled=self.enabled,car=self.car,phase=self.phase,run_id=self.run_id,reason=self.reason,vehicle=self.vehicle_status)
