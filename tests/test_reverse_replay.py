from types import SimpleNamespace as NS

from test_native_clock import adapter


class Actor:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, speed=0.0):
        self.x, self.y, self.yaw, self.speed = x, y, yaw, speed
        self.controls = []
        self.is_alive = True
    def set_transform(self, transform):
        self.x=transform.location.x;self.y=transform.location.y;self.yaw=transform.rotation.yaw
    def get_location(self):
        return NS(x=self.x, y=self.y, z=0.0)
    def get_transform(self):
        return NS(location=NS(x=self.x, y=self.y, z=0.0), rotation=NS(yaw=self.yaw))
    def get_velocity(self):
        return NS(x=-self.speed, y=0.0, z=0.0)
    def apply_control(self, control):
        self.controls.append(control)


def setup_worker(monkeypatch, path, actor):
    module = adapter(monkeypatch)
    class VehicleControl:
        def __init__(self, **kwargs):
            self.throttle=0.0;self.brake=0.0;self.steer=0.0;self.reverse=False;self.manual_gear_shift=False;self.gear=0
            for key,value in kwargs.items():setattr(self,key,value)
    module.carla.VehicleControl=VehicleControl
    module.carla.Location=lambda **kwargs:NS(**kwargs)
    module.carla.Rotation=lambda **kwargs:NS(**kwargs)
    module.carla.Transform=lambda location,rotation:NS(location=location,rotation=rotation)
    worker=module.Worker();worker.config={'arrival_distance':.5}
    worker.replay={'ego':path};worker.replay_i={'ego':0};worker.trajectories={'ego':(8,[],2.5,30,[])}
    return worker


def test_replay_does_not_finish_inside_old_one_point_five_meter_cutoff(monkeypatch):
    actor=Actor(x=.8);worker=setup_worker(monkeypatch,[(3.,0.,0.),(2.,0.,0.),(1.,0.,0.),(0.,0.,0.)],actor)
    assert worker.replay_step('ego',actor,True) is False
    assert actor.controls[-1].reverse is True and actor.controls[-1].throttle>0


def test_replay_corrects_heading_even_when_position_already_matches(monkeypatch):
    actor=Actor(x=.05,yaw=8.0);worker=setup_worker(monkeypatch,[(2.,0.,0.),(1.,0.,0.),(0.,0.,0.)],actor)
    worker.replay_i['ego']=2
    assert worker.replay_step('ego',actor,True) is True
    assert actor.x==0.0 and actor.y==0.0 and actor.yaw==0.0


def test_replay_waits_for_vehicle_to_stop_at_recorded_start_pose(monkeypatch):
    actor=Actor(x=.02,yaw=1.0,speed=.2);worker=setup_worker(monkeypatch,[(2.,0.,0.),(0.,0.,0.)],actor)
    worker.replay_i['ego']=1
    assert worker.replay_step('ego',actor,True) is False
    assert actor.controls[-1].brake==0.8
    actor.speed=0.0
    assert worker.replay_step('ego',actor,True) is True
    assert actor.x==0.0 and actor.y==0.0 and actor.yaw==0.0


def test_new_run_captures_clean_start_pose_in_replay_trace(monkeypatch):
    actor=Actor(x=-12.0,y=7.5,yaw=-23.0);module=adapter(monkeypatch)
    worker=module.Worker();worker.status='ready';worker.actors={'ego':actor}
    worker.specs={'ego':{'id':'ego','x':-12.,'y':7.5,'yaw':-23.}}
    worker.trace={'ego':[(999.,999.,180.)]}
    worker.world=NS(get_snapshot=lambda:NS(timestamp=NS(elapsed_seconds=2.)))
    worker.prepare_agents=lambda *_:None;worker.claim=lambda:None
    monkeypatch.setattr(module,'event',lambda *_:None)
    result=worker.start({'mode':'virtual','algorithm':'navigation'},[worker.specs['ego']])
    assert result['status']=='running'
    assert worker.trace=={'ego':[(-12.0,7.5,-23.0)]}
    assert worker.run_start_poses['ego']==(-12.0,7.5,-23.0)
    assert worker.run_start_transforms['ego'].location.x==-12.0


def test_reset_reverses_the_current_run_and_preserves_endpoint_heading(monkeypatch):
    actor=Actor(x=6.,y=1.,yaw=28.);module=adapter(monkeypatch)
    worker=module.Worker();worker.status='ready';worker.world=NS(get_snapshot=lambda:NS(timestamp=NS(elapsed_seconds=5.)))
    worker.actors={'ego':actor};worker.specs={'ego':{'id':'ego','x':1.,'y':2.,'yaw':-12.}}
    trace=[(1.,2.,-12.),(3.,2.5,3.),(6.,1.,28.)]
    worker.trace={'ego':trace};worker.run_start_poses={'ego':trace[0]}
    worker.claim=lambda:None
    monkeypatch.setattr(module,'event',lambda *_:None)
    result=worker.reset({'mode':'virtual'},[worker.specs['ego']])
    assert result['status']=='resetting'
    assert worker.replay['ego']==list(reversed(trace))
    assert worker.replay['ego'][-1]==(1.,2.,-12.)
    assert worker.trace=={}
from math import cos, sin, radians, tan, degrees


def test_reverse_tracker_replays_a_curved_path_to_recorded_pose(monkeypatch):
    module=adapter(monkeypatch)
    class VehicleControl:
        def __init__(self, **kwargs):
            self.throttle=0.0;self.brake=0.0;self.steer=0.0;self.reverse=False;self.manual_gear_shift=False;self.gear=0
            for key,value in kwargs.items():setattr(self,key,value)
    module.carla.VehicleControl=VehicleControl
    module.carla.Location=lambda **kwargs:NS(**kwargs);module.carla.Rotation=lambda **kwargs:NS(**kwargs);module.carla.Transform=lambda location,rotation:NS(location=location,rotation=rotation)
    wheelbase,max_steer,speed,dt=2.5,30.,2.,.05
    x,y,yaw=0.,0.,0.
    points=[(x,y,degrees(yaw))]
    for _ in range(150):
        steering=radians(6.)
        x+=speed*cos(yaw)*dt;y+=speed*sin(yaw)*dt;yaw+=speed*tan(steering)/wheelbase*dt
        if (x-points[-1][0])**2+(y-points[-1][1])**2>=.15**2:points.append((x,y,degrees(yaw)))
    actor=Actor(x=x,y=y,yaw=degrees(yaw),speed=.5)
    worker=module.Worker();worker.config={'arrival_distance':.5};worker.replay={'ego':list(reversed(points))};worker.replay_i={'ego':0};worker.trajectories={'ego':(2.,[],wheelbase,max_steer,[])}
    completed=False
    for _ in range(3000):
        completed=worker.replay_step('ego',actor,True)
        control=actor.controls[-1]
        actor.speed=max(0.0,actor.speed-2.0*control.brake*dt) if control.brake else max(0.0,actor.speed+(1.5*control.throttle-0.5*actor.speed)*dt)
        if actor.speed:
            signed_speed=-actor.speed;heading=radians(actor.yaw);steering=control.steer*radians(max_steer)
            actor.x+=signed_speed*cos(heading)*dt;actor.y+=signed_speed*sin(heading)*dt;actor.yaw=degrees(heading+signed_speed*tan(steering)/wheelbase*dt)

        if completed:break
    assert completed, f"state={(actor.x,actor.y,actor.yaw,actor.speed)} goal={points[0]} remain={((actor.x-points[0][0])**2+(actor.y-points[0][1])**2)**.5} index={worker.replay_i} steer={actor.controls[-1].steer} control={actor.controls[-1].__dict__}"
    assert ((actor.x-points[0][0])**2+(actor.y-points[0][1])**2)**.5<=.12
    assert abs(module.wrap(radians(actor.yaw-points[0][2])))<=radians(2.5)