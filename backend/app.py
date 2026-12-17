import asyncio,json,time,subprocess,psutil,shutil
from uuid import UUID, uuid4
from contextlib import asynccontextmanager
from pathlib import Path
from fastapi import FastAPI,HTTPException,WebSocket,WebSocketDisconnect,Body,Request
from fastapi.responses import FileResponse,StreamingResponse,Response
from fastapi.staticfiles import StaticFiles
from pydantic import ValidationError
from .config import ConsoleConfig,ActorConfig,DEFAULT_ACTORS,PARAMETERS,ROOT,RUNTIME,ALGORITHM_ROOT,EXAMPLES_ROOT
from .history import History,run_list
from .opendrive import local_map,map_list,parse_map
from .recording import Recorder,safe_file
from .resources import sample_resources,resource_history
from .catalog import catalog,build_command
from .bridge import CarlaBridge,ExampleProcess
from .fleet import FleetSource
from .vehicle_enrollment import enrollment_router
from .coords import display_frame, X_SCALE
from .navigation_limits import physical_curvature_in_map
from .synchronized import aligned_actor_specs, mocap_actor_drafts, ACTOR_TO_RIGID_BODY
from .physical_tracker import PhysicalTracker
from .algorithms import catalog as algorithm_catalog, normalize as algorithm_normalize, apply_control, apply_formation, controller_settings, save_profile, verify_controller
from .algorithm_profiles import car_name as actor_car_name, profile as algorithm_profile
from .planning_map import PlanningMapStore
from .run_records import RunRecords
from .record_figures import definitions as record_plot_definitions, figure_bytes
from .speed_limits import validate_controller_speed
from .navigation_limits import actor_route_speed


def _merge_specs(base, aligned):
    """Save the aligned starts and retain vehicles missing a fresh pose."""
    updates = {actor['id']: actor for actor in aligned}
    merged = [updates.pop(actor['id'], actor) for actor in base]
    return [*merged, *updates.values()]
from .server import CarlaServer


class Session:
    def __init__(self,output):
        output.mkdir(parents=True,exist_ok=True);self.output=output;self.config=ConsoleConfig();self.actors=[dict(a) for a in DEFAULT_ACTORS]
        self.history=History();self.cursor=min(16.1,self.history.duration);self.status='ready';self.source='live';self.rate=1.;self.resources={}
        self.trackers={name:PhysicalTracker(car=name) for name in ACTOR_TO_RIGID_BODY.values()};self.physical_tracker=self.trackers['Rcar1'];self.recorder=Recorder(output/'recordings');self.bridge=CarlaBridge(on_snapshot=self.record_live);self.example=ExampleProcess();self.fleet=FleetSource()
        self.run_records=RunRecords(output/'run-records')
        self.record_controller_status={}
        self.record_controller_at=0.
        self.record_started=False
        self.record_status_task=None
        self.algorithm_runtime=dict(virtual={},physical={},checked_at=None)
        self.sync_start_token = None
        self.start_request = None
        self.connection=dict(connected=False,host='127.0.0.1',port=2000,server_version=None,client_version=None,map='ZUT_Map_Ramp')
        self.events=[dict(message='虚拟车为 CARLA actor，真实物理车等待 ROS 接入',level='info',at=time.time())];self.last_record=None
        self.map=local_map();self.revision=1;self.server=CarlaServer(output);self.server_state=self.server.state();self.lifecycle_task=None;self.attach_at=0;self.attach_task=None
        self.planning_store=PlanningMapStore(output);self.planning_document=None;self.planning_lock=asyncio.Lock()
        saved=output/'config.json'
        if saved.exists():
            try:self.config=ConsoleConfig(**{**{k:v for k,v in json.loads(saved.read_text()).items() if k in ConsoleConfig.model_fields},'algorithm':'navigation'})
            except (ValueError,OSError):pass
        saved_scene=output/'scene.json'
        if saved_scene.exists():
            try:self.actors=[ActorConfig(**{**a,'goal_yaw':a.get('goal_yaw',a.get('yaw',90))}).model_dump() for a in json.loads(saved_scene.read_text())]
            except (ValueError,OSError,TypeError):pass
        previous=output/'last-world.json'
        if previous.exists():
            try:
                name=json.loads(previous.read_text())['name'];self.map=local_map(name)
                self.connection['map']=name;self.source='live';self.status='stopped'
            except (ValueError,OSError,KeyError):pass
    def remember_map(self):
        (self.output/'last-world.json').write_text(json.dumps({'name':self.map['name']}))
    def event(self,message,level='info'):
        self.events.append(dict(message=message,level=level,at=time.time()));self.events=self.events[-30:]
    def record_live(self,snapshot):
        if self.config.mode=='synchronized':
            for _t in self.trackers.values():_t.observe(snapshot)
        if self.source=='live' and self.recorder.active:self.recorder.write(snapshot)
    def tracking(self):
        """当前正在跟踪的物理车（任意一辆在跟踪即视为运行中）。"""
        return [_t for _t in self.trackers.values() if _t.enabled]

    def finish_run_record(self, reason, record_id=None, detail=None):
        if not self.run_records.active:
            return None
        record_id = record_id or self.run_records.info['id']
        if record_id != self.run_records.info['id']:
            return None
        try:
            self.run_records.sample(self.snapshot(), self.fleet.snapshot()['vehicles'], self.record_controller_status, force=True, record_id=record_id)
        except (OSError, ValueError) as exc:
            self.event('末帧写入失败：' + str(exc), 'warning')
        try:
            info = self.run_records.stop(reason, record_id=record_id, detail=detail)
        except OSError as exc:
            self.event('运行记录保存失败：' + str(exc), 'error')
            raise
        if info:
            self.event('本次运行数据已保存')
        return info

    async def stop_physical(self,reason='console_stop'):
        participants = [tracker for tracker in self.trackers.values() if tracker is self.physical_tracker or tracker.enabled]
        for tracker in self.trackers.values():
            tracker.disable(reason)

        async def stop_one(tracker):
            try:
                return await asyncio.to_thread(tracker.stop, reason)
            except (OSError,ValueError) as exc:
                try:await asyncio.to_thread(self.fleet.drive,tracker.car,0.0,0.0,0.0)
                except (OSError,ValueError) as fallback:self.event(tracker.label+'停车链路异常：'+str(fallback),'error')
                self.event(tracker.label+' 控制器连接异常，已尝试独立 ROS 零速停车：'+str(exc),'warning')
                return None

        results = await asyncio.gather(*(stop_one(tracker) for tracker in participants))
        return results[0]
    def snapshot(self):
        if self.source=='live':
            s=self.bridge.snapshot or dict(source='live',t=0,frame=0,virtual=None,physical=None,obstacles=[],error=None,control={})
            if self.bridge.process and self.bridge.process.poll() is not None:s={**s,'status':'error','connection_lost':True}
            if not self.connection['connected']:s={**s,'status':'disconnected','connection_lost':True,'virtual':None,'physical':None,'error':None,'control':{},'camera':False}
            fleet=self.fleet.snapshot()
            s={**s,'received_at':s.get('received_at'),'physical_fleet':fleet['vehicles'],'fleet_online':fleet['online']}
            if self.config.mode in ('physical','synchronized'):
                ego=next((v for v in fleet['vehicles'] if v['id']=='Rcar1'
                          and v.get('x') is not None and v.get('y') is not None),None)
                s={**s,'physical':ego}
                if self.config.mode=='physical':s={**s,'virtual':None}
            return s
        s=self.history.sample(self.cursor)
        return {**s,'virtual':s['physical'],'physical':None,'error':None,'iou':None,'windows':None,'legacy_archive':True,'control':{k:v for k,v in s['control'].items() if k in ['throttle','brake','steer']}}
    def state(self):
        snap=self.snapshot()
        if self.bridge.disconnected or (self.bridge.process and self.bridge.process.poll() is not None):self.connection['connected']=False
        live_status=snap.get('status') if self.source=='live' else None
        if self.source=='live' and self.config.mode=='physical' and self.status in ('running','stopped'):
            live_status=self.status
        _tr=self.tracking()
        if self.source=='live' and _tr and live_status in ('ready','completed'):
            live_status='resetting' if _tr[0].phase=='resetting' else 'running'
        if self.start_request:
            live_status = 'stopping' if self.start_request['cancelled'] else 'preparing'
        fleet=self.fleet.snapshot()
        return dict(snapshot=snap,status=live_status or self.status,source=self.source,cursor=self.cursor,duration=self.history.duration,
            map_name=self.map['name'],server=self.server_state,connection=self.connection,resources=self.resources,config={**self.config.model_dump(),'algorithms':algorithm_normalize(self.config.algorithms)},revision=self.revision,
            recording=self.recorder.info if self.recorder.active else None,events=self.events[-8:],example=self.example.state(),
            run_recording=dict(self.run_records.info) if self.run_records.active else None,
            native_events=list(self.bridge.events)[-5:],rate=self.rate,fleet=fleet,mocap_actor_drafts=mocap_actor_drafts(self.actors,fleet),physical_tracking=self.physical_tracker.status(),planning_revision=self.planning_document['revision'] if self.planning_document and self.planning_document['map_name']==self.map['name'] else None)
    async def attach(self):
        info=await asyncio.to_thread(self.bridge.call,'connect',host='127.0.0.1',port=self.server.port)
        self.planning_document=None
        geometry=info.pop('geometry',None);opendrive=info.pop('opendrive',None)
        self.connection={**info,'connected':True,'host':'127.0.0.1','port':self.server.port}
        self.source='live';self.status='ready'
        try:self.map=geometry or parse_map(opendrive,info['map']);self.remember_map()
        except (ValueError,KeyError,TypeError):pass
        self.event('已连接 CARLA '+info['server_version'])
    async def lifecycle(self,action):
        try:
            if self.attach_task and not self.attach_task.done():
                self.attach_task.cancel()
                try:await self.attach_task
                except asyncio.CancelledError:pass
            if action=='start':await asyncio.to_thread(self.bridge.close)
            if action in ['stop','restart']:
                self.run_records.stop('server_'+action)
                if self.tracking():await self.stop_physical('carla_server_'+action)
                await asyncio.to_thread(self.example.stop)
                await asyncio.to_thread(self.bridge.close)
                self.connection['connected']=False
                if self.recorder.active:self.recorder.stop()
                await asyncio.to_thread(self.server.stop)
                self.source='live';self.status='stopped';self.bridge.snapshot=None
            if action in ['start','restart']:
                await asyncio.to_thread(self.server.start)
            self.event({'start':'CARLA 已启动','stop':'CARLA 已停止','restart':'CARLA 已重启'}[action])
        except (ValueError,OSError,psutil.Error) as e:
            self.server.error=str(e);self.event(str(e),'error')
        finally:
            self.server.phase=None;self.server_state=await asyncio.to_thread(self.server.state);self.lifecycle_task=None
    async def attach_safely(self):
        try:await self.attach()
        except (ValueError,OSError) as e:self.event('CARLA 客户端连接失败：'+str(e),'error')
    async def watch_server(self):
        previous=None
        while True:
            try:
                self.server_state=await asyncio.to_thread(self.server.state)
                current=self.server_state['status']
                if current not in ['running','unmanaged']:
                    self.connection['connected']=False
                    if current in ['stopped','error'] and previous in ['running','starting']:
                        self.run_records.stop('server_'+current)
                        self.event(self.server_state.get('error') or 'CARLA 已退出，可重新启动','error' if current=='error' else 'info')
                        if self.recorder.active:self.recorder.stop()
                now=time.monotonic()
                if current=='running' and not self.connection['connected'] and now-self.attach_at>10 and not self.lifecycle_task and (not self.attach_task or self.attach_task.done()):
                    self.attach_at=now;self.attach_task=asyncio.create_task(self.attach_safely())
                previous=current
            except (OSError,psutil.Error) as e:
                self.connection['connected']=False
                self.server_state={**self.server_state,'error':'无法读取 CARLA 进程状态：'+str(e)}
            await asyncio.sleep(.5)
    async def watch_tracking(self):
        token = None
        virtual_held = False
        healthy_since = None
        while True:
            if self.sync_start_token:
                await asyncio.sleep(.05)
                continue
            trackers = self.tracking()
            if token and not any(tracker.hold_token == token for tracker in trackers):
                token, virtual_held, healthy_since = None, False, None
            if trackers:
                reasons = await asyncio.gather(*(asyncio.to_thread(tracker.check) for tracker in trackers))
                reason = next((reason for reason in reasons if reason), None)
                if reason and self.tracking():
                    try:
                        self.finish_run_record('safety_stop', detail=reason)
                    except OSError:
                        pass
                    await self.stop_physical(reason)
                    try:
                        await asyncio.to_thread(self.bridge.call, 'stop', timeout=3)
                    except (ValueError, OSError) as exc:
                        self.event('CARLA 停车未确认：' + str(exc), 'error')
                    self.status = 'stopped'
                    self.event(reason + '；已下发车队停车指令', 'error')
                elif self.tracking():
                    interruption = next((tracker.recovery_issue for tracker in self.tracking() if tracker.recovery_issue), None)
                    if interruption and token is None:
                        token = uuid4().hex
                        for tracker in self.tracking():
                            tracker.set_hold(token)
                        self.event(interruption + '。任务已暂停，等待恢复后继续', 'warning')
                    if token:
                        if not virtual_held:
                            try:
                                result = await asyncio.to_thread(self.bridge.call, 'sync_hold', timeout=2, hold=True)
                                virtual_held = result.get('held', False)
                            except (ValueError, OSError):
                                await asyncio.sleep(.25)
                        current = self.tracking()
                        ready = current and all(tracker.hold_token == token and tracker.can_resume(token) for tracker in current)
                        if ready and virtual_held:
                            now = time.monotonic()
                            healthy_since = healthy_since or now
                            if now-healthy_since >= 1.0:
                                try:
                                    result = await asyncio.to_thread(self.bridge.call, 'sync_hold', timeout=2, hold=False)
                                except (ValueError, OSError):
                                    await asyncio.sleep(.25)
                                else:
                                    if result.get('resumed') and self.tracking():
                                        for tracker in self.tracking():
                                            if tracker.hold_token == token:
                                                tracker.set_hold(None)
                                        self.event('三车同步所需数据已恢复，继续本次任务')
                                        token, virtual_held, healthy_since = None, False, None
                        else:
                            healthy_since = None
            await asyncio.sleep(.05)

    async def pump(self):
        last=time.monotonic();res_at=0
        while True:
            now=time.monotonic();elapsed=now-last;last=now
            if self.source=='recorded' and self.status=='running':
                self.cursor=min(self.history.duration,self.cursor+elapsed*self.rate)
                if self.cursor>=self.history.duration:
                    self.status='completed';self.event('历史实验回放结束')
                    if self.recorder.active:self.recorder.stop()
            snap=self.snapshot()
            if self.run_records.active:
                record_id = self.run_records.info['id']
                if self.record_status_task and self.record_status_task.done():
                    for name,result in self.record_status_task.result():
                        if result:self.record_controller_status[name]=result
                    self.record_status_task=None
                if now-self.record_controller_at>=.10 and not self.record_status_task:
                    self.record_controller_at=now
                    def query_controller(name,tracker):
                        try:
                            sample=tracker.poll_status()
                            status=sample['status']
                            with tracker.lock:
                                if tracker.enabled and tracker.target and time.monotonic()-tracker.received<1.:
                                    status=dict(status,target=dict(tracker.target))
                            return name,dict(received_at=sample['received_at'],status=status)
                        except (OSError,ValueError):return name,None
                    online={row['id'] for row in self.fleet.snapshot()['vehicles'] if row['online']}
                    async def query_all():
                        return await asyncio.gather(*(asyncio.to_thread(query_controller,name,tracker) for name,tracker in self.trackers.items() if name in online))
                    self.record_status_task=asyncio.create_task(query_all())
                status = snap.get('status')
                current_run = (snap.get('received_at') or 0.) >= self.run_records.started_wall
                self.record_started = self.record_started or (current_run and status == 'running')
                terminal = status in ('completed','stopped') and current_run
                fault = status in ('error','disconnected')
                if self.record_started and self.config.mode != 'physical' and (terminal or fault) and not self.tracking():
                    try:
                        self.finish_run_record('error' if fault else status, record_id=record_id)
                    except OSError:
                        pass
                else:
                    await asyncio.to_thread(self.run_records.sample, snap, self.fleet.snapshot()['vehicles'], dict(self.record_controller_status), record_id=record_id)
            key=(snap.get('source'),snap.get('frame'))
            if self.recorder.active and self.source=='recorded' and key!=self.last_record:
                self.recorder.write(snap);self.last_record=key
            if now-res_at>1:
                try:self.resources=await asyncio.to_thread(sample_resources)
                except (OSError,ValueError):pass
                res_at=now
            await asyncio.sleep(.05)


def create_app(output=None):
    session=Session(Path(output) if output else RUNTIME)
    from .fleet_recovery import FleetRecovery
    recovery = FleetRecovery(session)
    @asynccontextmanager
    async def lifespan(app):
        task=asyncio.create_task(session.pump());monitor=asyncio.create_task(session.watch_server())
        tracking_monitor = asyncio.create_task(session.watch_tracking())
        recovery_task = asyncio.create_task(recovery.watch())
        yield
        pending=[recovery_task,task,monitor,tracking_monitor]+([session.attach_task] if session.attach_task else [])
        if session.record_status_task:pending.append(session.record_status_task)
        for job in pending:job.cancel()
        await asyncio.gather(*pending,return_exceptions=True)
        if session.recorder.active:session.recorder.stop()
        session.run_records.stop('service_shutdown')
        if session.tracking():await session.stop_physical('console_shutdown')
        await asyncio.to_thread(session.example.stop);await asyncio.to_thread(session.bridge.close)
    app=FastAPI(title='CARLA DT Console',lifespan=lifespan)
    app.state.session=session
    app.include_router(enrollment_router(session))
    async def planning_document():
        if session.source!='live' or not session.connection['connected']:
            raise HTTPException(409,'请先连接实时 CARLA 地图')
        if not session.planning_document or session.planning_document['map_name']!=session.map['name']:
            seed=await asyncio.to_thread(session.bridge.call,'planning_surface',timeout=45)
            session.planning_document=await asyncio.to_thread(session.planning_store.initialize,seed)
        return session.planning_document

    @app.get('/api/planning-map')
    async def get_planning_map():
        async with session.planning_lock:
            try:return await planning_document()
            except (ValueError,OSError,KeyError,TypeError) as error:raise HTTPException(409,str(error))

    @app.post('/api/planning-map')
    async def save_planning_map(payload:dict=Body(...)):
        async with session.planning_lock:
            if session.snapshot().get('status') in ('running','resetting','stopping','preparing','manual') or session.example.active or session.tracking():
                raise HTTPException(409,'请先停止车辆和示例，再保存障碍区域')
            try:
                current=await planning_document()
                document=await asyncio.to_thread(session.planning_store.save,payload,current,payload.get('reset') is True)
            except (ValueError,OSError,KeyError,TypeError) as error:raise HTTPException(422,str(error))
            session.planning_document=document
            session.revision+=1
            session.event('障碍区域已保存，可行驶区域已更新，下次规划生效')
            return document
    @app.post('/api/fleet/connect')
    async def connect_fleet():
        return {'message': await recovery.connect(manual=True)}

    @app.get('/api/bootstrap')
    async def bootstrap():
        return {**session.state(),'actors':session.actors,'map':session.map,'maps':map_list(),'runs':run_list(),
            'parameters':[dict(group=g,key=k,label=l,unit=u,min=lo,max=hi,default=getattr(ConsoleConfig(),k)) for g,k,l,u,lo,hi in PARAMETERS],
            'examples':catalog(),'algorithm_root':str(ALGORITHM_ROOT),'examples_root':str(EXAMPLES_ROOT),'coords':display_frame(),'algorithms':algorithm_catalog()}
    @app.get('/api/sync/{car}/target')
    async def sync_target(car:str):
        tracker=session.trackers.get(car)
        if tracker is None:raise HTTPException(404,'未配置 '+car+' 的虚实同步跟踪')
        return tracker.packet()
    @app.get('/api/sync/{car}/status')
    async def sync_status(car:str):
        tracker=session.trackers.get(car)
        if tracker is None:raise HTTPException(404,'未配置 '+car+' 的虚实同步跟踪')
        return tracker.status()
    @app.get('/api/health')
    async def health():return dict(ok=True,service='carlaDT-service')
    @app.get('/api/traces')
    async def traces():
        points=[]
        for p in session.history.traces():
            points.append({**p,'vx':p['px'],'vy':p['py'],'vv':p['pv'],'heading_v':p['heading_p'],'px':None,'py':None,'pv':None,'heading_p':None,'error':None,'es':None,'ed':None,'eh':None,'iou':None,'virtual_delta':None,'requested_throttle':None,'requested_brake':None})
        return dict(source='recorded',run=session.history.run,points=points,summary=session.history.summary)
    @app.get('/api/resources')
    async def resources():return dict(current=session.resources,history=resource_history())
    @app.get('/api/recordings')
    async def recordings():return dict(recordings=session.recorder.listing(),runs=run_list())
    @app.get('/api/run-records')
    async def run_records():
        return dict(records=await asyncio.to_thread(session.run_records.listing),groups=record_plot_definitions(),active=session.run_records.info if session.run_records.active else None)
    @app.post('/api/run-records/stop')
    async def stop_run_record(payload:dict=Body(...)):
        record_id = payload.get('id')
        if not isinstance(record_id, str) or not record_id:
            raise HTTPException(400, '缺少当前记录编号')
        try:
            info = session.finish_run_record('recording_stopped', record_id=record_id)
        except OSError as exc:
            raise HTTPException(500, '保存运行记录失败：' + str(exc)) from exc
        return dict(record=info, active=session.run_records.info if session.run_records.active else None)
    @app.get('/api/run-records/{name}/data')
    async def run_record_data(name:str,car:str='Rcar1'):
        try:
            info,rows=await asyncio.to_thread(session.run_records.read,name,car)
            return dict(info=info,car=car,rows=rows)
        except (ValueError,FileNotFoundError) as exc:raise HTTPException(404,str(exc))
    @app.get('/api/run-records/{name}/csv')
    async def run_record_csv(name:str):
        try:return FileResponse(session.run_records.folder(name)/'telemetry.csv',media_type='text/csv; charset=utf-8',filename=name+'.csv')
        except (ValueError,FileNotFoundError) as exc:raise HTTPException(404,str(exc))
    @app.get('/api/run-records/{name}/video/{kind}')
    async def run_record_video(name: str, kind: str):
        try:
            path = await asyncio.to_thread(session.run_records.video_file, name, kind)
        except (ValueError, FileNotFoundError) as exc:
            raise HTTPException(404, str(exc)) from exc
        return FileResponse(path, media_type='video/mp4', filename=path.name)

    @app.get('/api/run-records/{name}/figure')
    async def run_record_figure(name:str,car:str='Rcar1',group:str='error',format:str='svg',start:float|None=None,end:float|None=None,width:int|None=None,height:int|None=None,download:bool=False,encoded:bool=False,speed_source:str='virtual'):
        import math
        if any(value is not None and (not math.isfinite(value) or value<0.) for value in (start,end)) or (start is not None and end is not None and end<=start):
            raise HTTPException(422,'时间范围无效')
        try:
            info,rows=await asyncio.to_thread(session.run_records.read,name,'all' if group=='pose' else car)
            if group=='pose':
                by_car={name:[] for name in info.get('cars', ('Rcar1','Rcar2','Rcar3'))}
                for row in rows:
                    by_car.setdefault(row['car'], []).append(row)
                rows=by_car
            data=await asyncio.to_thread(figure_bytes,rows,car,group,format,start,end,ROOT/'frontend/public/fonts',speed_source=speed_source)
            if encoded:
                import base64
                return dict(data=base64.b64encode(data).decode('ascii'),format=format)
            media={'svg':'image/svg+xml','pdf':'application/pdf','png':'image/png'}[format]
            if download:media='application/octet-stream'
            return Response(data,media_type=media,headers={'Content-Disposition':('attachment' if download else 'inline')+'; filename="'+name+'-'+car+'-'+group+'.'+format+'"','Cache-Control':'no-cache'})
        except (ValueError,FileNotFoundError,KeyError) as exc:raise HTTPException(404,str(exc))
    @app.post('/api/physical')
    async def physical_drive(payload:dict=Body(...)):
        action=payload.get('action');car=payload.get('car')
        if car=='Rcar1' and session.physical_tracker.enabled:raise HTTPException(409,'请先停止Rcar1虚实同步跟踪，再接管键盘控制')
        if action not in ['enter','drive','exit']:raise HTTPException(400,'未知操作')
        if not session.fleet.host_for(car):raise HTTPException(400,'请选择车队中的物理车')
        if action!='exit' and session.config.mode=='virtual':raise HTTPException(409,'请先切换到“只控制物理车”或“虚实同步控制”模式再接管物理车')
        if action=='enter':
            row=next((v for v in session.fleet.snapshot()['vehicles'] if v['id']==car),None)
            if not row or not row.get('online'):
                raise HTTPException(409,(row['label'] if row else car)+' 当前不在线，无法接管')
            session.event('已接管 '+(row['label'] if row else car)+' 的键盘控制')
        try:
            values=(payload.get('linear') or 0,payload.get('angular') or 0,payload.get('steer')) if action=='drive' else (0,0,0)
            recovery.manual_until = time.monotonic() + 15
            result=await asyncio.to_thread(session.fleet.drive,car,*values,require_driver=action=='enter')
        except ValueError as exc:
            raise HTTPException(502,str(exc))
        if action=='exit':session.event('已结束 '+str(car)+' 的键盘控制')
        return result
    @app.post('/api/config')
    async def config(payload:dict=Body(...)):
        if session.start_request:raise HTTPException(409,'请先停止轨迹规划再修改配置')
        if session.tracking():raise HTTPException(409,'请先停止虚实同步跟踪再修改配置')
        if session.recorder.active:raise HTTPException(409,'请先关闭数据记录再修改配置')
        if (session.source=='recorded' and session.status=='running') or (session.source=='live' and session.snapshot().get('status') in ['running','resetting','stopping','preparing','manual']):raise HTTPException(409,'运行中不能修改配置，请先停止')
        try:new=ConsoleConfig(**{**session.config.model_dump(),**payload})
        except ValidationError as e:raise HTTPException(422,str(e))
        new.algorithms=algorithm_normalize(new.algorithms)
        if new.mode in ('synchronized', 'physical') and new.mode != session.config.mode:
            synchronize = new.mode == 'synchronized'
            if synchronize and (session.source != 'live' or not session.connection['connected']):
                raise HTTPException(409, '请先连接实时 CARLA')
            try:
                specs = aligned_actor_specs(session.actors, session.fleet.snapshot(), include_detected=True, require_pose=synchronize)
                if synchronize:
                    await asyncio.to_thread(session.bridge.call, 'rebuild', config=new.model_dump(), actors=specs)
            except (ValueError, OSError) as exc:
                raise HTTPException(409, str(exc)) from exc
            if specs:
                session.actors = _merge_specs(session.actors, specs)
                (session.output/'scene.json').write_text(json.dumps(session.actors, ensure_ascii=False, indent=2))
            if synchronize:
                session.status = 'ready'
            skipped = len(session.actors) - len(specs)
            message = '已从实时动捕更新 %d 辆车的起点位姿' % len(specs)
            if synchronize:
                message += '并生成对应虚拟车'
            if skipped:
                message += '，%d 辆车暂无有效位姿' % skipped
            session.event(message, 'info' if specs else 'warning')
        session.config=new;session.revision+=1;(session.output/'config.json').write_text(new.model_dump_json(indent=2))
        session.event('实验配置已保存，将在下次启动时生效');return dict(config=new.model_dump(),revision=session.revision)
    @app.post('/api/algorithms/apply')
    async def algorithms_apply(payload:dict=Body(...)):
        category=payload.get('category')
        if session.start_request or session.tracking() or session.state()['status'] in ('running','resetting','preparing','stopping','manual'):
            raise HTTPException(409,'请停止运行后应用算法参数')
        if 'scope' in payload:
            cars=set(session.trackers)|{actor_car_name(actor['id']) for actor in session.actors}
            scope,car=payload['scope'],payload.get('car')
            if scope not in ('current','all') or car not in cars:
                raise HTTPException(422,'车辆或应用范围无效')
            if category=='formation' and car!='Rcar1':
                raise HTTPException(422,'编队节点部署在 Rcar1')
            targets=sorted(cars) if scope=='all' and category!='formation' else [car]
            algorithms=algorithm_normalize(session.config.model_dump()['algorithms'])
            algorithm,values=payload.get('algorithm'),payload.get('values',{})
            try:
                if category=='control' and values:
                    for target in targets:
                        confirmed=session.algorithm_runtime['physical'].get(target,{})
                        if confirmed.get('algorithm')!=algorithm or not set(values)<=set(confirmed.get('values',{})):
                            raise ValueError(target+' 尚未回读此算法的参数，不能批量应用这些参数')
                save_profile(algorithms,targets,category,algorithm,values)
                if category=='formation':
                    algorithms['selection']['formation']=algorithm
                    algorithms['values'][algorithm].update(values)
            except (TypeError,ValueError) as exc:
                raise HTTPException(422,str(exc))
            session.config.algorithms=algorithms
            session.revision+=1
            (session.output/'config.json').write_text(session.config.model_dump_json(indent=2))
            return dict(ok=True,cars=targets,revision=session.revision)
        algorithms=algorithm_normalize(session.config.algorithms)
        try:
            if category=='control':
                controller=algorithms['selection'].get('control') or 'backstepping'
                result=await asyncio.to_thread(apply_control,controller,algorithms['values'].get(controller,{}))
                session.event('车端控制算法已下发：'+controller)
                return dict(ok=True,category=category,result=result)
            if category=='formation':
                if not algorithms['selection'].get('formation'):
                    raise ValueError('请先在编队规划里选择要启用的算法')
                result=await asyncio.to_thread(apply_formation,algorithms['values'].get('neso_tube_mpc',{}),payload.get('start',True))
                session.event('编队规划已下发：neso_tube_mpc')
                return dict(ok=True,category=category,result=result)
            raise ValueError('该大类不需要下发：'+str(category))
        except (ValueError,OSError,subprocess.SubprocessError) as e:
            raise HTTPException(409,str(e))
    async def refresh_controller_settings():
        async def read(car,tracker):
            try:
                return car,controller_settings(await asyncio.to_thread(tracker.request,'/status'),car)
            except (OSError,ValueError) as exc:
                return car,dict(error='车端离线或未返回生效参数',detail=str(exc)[:120])
        return dict(await asyncio.gather(*(read(car,tracker) for car,tracker in session.trackers.items())))

    @app.get('/api/algorithms/runtime')
    async def algorithms_runtime(refresh:bool=False):
        if refresh and not session.start_request:
            physical=await refresh_controller_settings()
            if not session.start_request:
                session.algorithm_runtime['physical']=physical
        return session.algorithm_runtime
    @app.post('/api/server')
    async def server_control(payload:dict=Body(...)):
        action=payload.get('action')
        try:session.server.begin(action)
        except ValueError as e:raise HTTPException(409,str(e))
        session.server_state=session.server.state()
        session.lifecycle_task=asyncio.create_task(session.lifecycle(action))
        return session.state()
    @app.post('/api/connect')
    async def connect(payload:dict=Body(default={})):
        if session.recorder.active:raise HTTPException(409,'请先关闭数据记录再切换CARLA连接')
        if session.status=='running' or session.example.active:raise HTTPException(409,'请先停止当前会话')
        host=payload.get('host','127.0.0.1')
        try:port=int(payload.get('port',2000))
        except (TypeError,ValueError):raise HTTPException(400,'RPC端口必须是有效整数')
        if host not in ['127.0.0.1','localhost'] or not 1024<=port<=65535:raise HTTPException(400,'当前服务仅允许连接本机 CARLA 端口')
        try:info=await asyncio.to_thread(session.bridge.call,'connect',host=host,port=port)
        except (OSError,ValueError) as e:raise HTTPException(503,str(e))
        geometry=info.pop('geometry',None);opendrive=info.pop('opendrive',None)
        session.connection={**info,'connected':True,'host':host,'port':port};session.source='live';session.status='ready'
        session.planning_document=None
        try:session.map=geometry or parse_map(opendrive,info['map']);session.remember_map()
        except (ValueError,KeyError,TypeError):pass
        session.event('已连接 CARLA '+info['server_version']);return dict(connection=session.connection,map=session.map)
    @app.post('/api/camera/offer')
    async def camera_offer(payload: dict = Body(...)):
        from . import camera_relay
        car, sdp = payload.get('car'), payload.get('sdp')
        host = session.fleet.host_for(car)
        if not host or not isinstance(sdp, str) or len(sdp) > 60000 or payload.get('type') != 'offer':
            raise HTTPException(400, '无效的相机连接请求')
        try:
            return await camera_relay.request(host, '/offer', 'POST', dict(type='offer', sdp=sdp))
        except (ValueError, OSError) as exc:
            raise HTTPException(503, '车端相机暂不可用') from exc

    @app.post('/api/camera/{car}/session/{viewer}')
    @app.delete('/api/camera/{car}/session/{viewer}')
    async def camera_session(car: str, viewer: UUID, request: Request):
        from . import camera_relay
        host = session.fleet.host_for(car)
        if not host:raise HTTPException(404, '未知车辆')
        try:
            await camera_relay.request(host, '/session/' + viewer.hex, request.method)
        except (ValueError, OSError) as exc:
            raise HTTPException(503, '车端相机会话已断开') from exc
        return Response(status_code=204)

    @app.get('/api/camera/status')
    async def camera_status():
        from . import camera_relay
        return await camera_relay.status(session.fleet.snapshot()['vehicles'])

    @app.post('/api/command')
    async def command(payload:dict=Body(...)):
        action=payload.get('action')
        if action not in ['start','stop','reset','seek','source','rate','select_run','manual','release','camera','video','destroy_owned','recreate']:raise HTTPException(400,'未知操作')
        launch_token = None
        launch_pending = False
        run_video = None
        start_request = None
        cancelled_request = session.start_request if action == 'stop' else None
        if cancelled_request is not None:
            cancelled_request['cancelled'] = True

        def check_start():
            if start_request is not None and start_request['cancelled']:
                raise ValueError('轨迹规划已取消')

        stop_record_id = session.run_records.info['id'] if action == 'stop' and session.run_records.active else None
        try:
            if action=='start' and session.source=='live' and session.run_records.active:
                raise ValueError('已有运行数据记录，请先停止当前运行')
            if action=='source':
                if session.recorder.active:raise ValueError('请先关闭当前数据记录，再切换来源')
                if session.status=='running' or session.example.active or (session.source=='live' and session.snapshot().get('status') in ['running','resetting','stopping']):raise ValueError('请先停止当前会话')
                if payload.get('source')!='recorded':raise ValueError('请使用连接按钮进入实时模式')
                if not session.history.rows:raise ValueError('缺少此历史实验的遥测文件，无法回放')
                if session.source=='live' and session.connection['connected']:await asyncio.to_thread(session.bridge.call,'release')
                session.source='recorded';session.status='ready';session.map=local_map()
            elif action=='select_run':
                if session.recorder.active:raise ValueError('请先关闭当前记录任务')
                if session.source=='live' and session.snapshot().get('status') in ['running','resetting','stopping','manual']:raise ValueError('请先停止 CARLA 控制再打开归档')
                history=History(payload['run'])
                if not history.rows:raise ValueError('缺少此历史实验的遥测文件，无法回放')
                session.map=local_map();session.history=history;session.source='recorded';session.cursor=0;session.status='ready'
            elif action=='rate':
                rate=float(payload['rate'])
                if rate not in [.25,.5,1,2,4]:raise ValueError('不支持的回放倍率')
                session.rate=rate
            elif session.source=='recorded':
                if action=='start':
                    if session.sync_start_token:
                        raise ValueError('虚实同步正在握手')
                    if session.cursor>=session.history.duration:session.cursor=0
                    session.status='running';session.event('开始历史回放（非实时控制）')
                elif action=='stop':session.status='stopped';session.event('历史回放已停止')
                elif action=='reset':session.cursor=0;session.status='ready';session.event('历史回放已返回首帧；未移动车辆')
                elif action=='seek':session.cursor=max(0,min(session.history.duration,float(payload['t'])))
                else:raise ValueError('此操作需要连接实时 CARLA')
            else:
                if action=='start':
                    if session.start_request:
                        raise ValueError('正在规划轨迹')
                    if session.snapshot().get('status') in ('running','resetting','stopping','preparing','manual'):
                        raise ValueError('请先停止当前运行')
                    if session.config.mode != 'physical':
                        start_request = session.start_request = dict(id=uuid4().hex, cancelled=False)
                    session.algorithm_runtime=dict(virtual={},physical={},checked_at=time.time())
                    session.algorithm_runtime['physical']=await refresh_controller_settings()
                    check_start()
                    session.record_started=False
                    session.record_controller_status={}
                    session.record_controller_at=0.
                    if session.record_status_task:session.record_status_task.cancel()
                    session.record_status_task=None
                    if payload.get('record_data', True) and payload.get('record_video') is True:
                        if not session.connection['connected']:
                            raise ValueError('录制俯视视频需要先连接 CARLA')
                        if not shutil.which('ffmpeg'):
                            raise ValueError('服务器缺少 FFmpeg 视频编码器')
                        run_video = dict(id=session.run_records.new_id(), map=session.map,
                                         stop_camera=lambda record_id: session.bridge.call('run_camera_stop', timeout=5, record_id=record_id))
                if action in ('stop','release','destroy_owned','recreate') and (session.config.mode=='synchronized' or session.tracking()):
                    await session.stop_physical('console_'+action)
                if session.example.active:raise ValueError('示例正在独占运行，请先停止示例')
                if action=='recreate':
                    specs=aligned_actor_specs(session.actors,session.fleet.snapshot(),include_detected=True) if session.config.mode=='synchronized' else session.actors
                    response=await asyncio.to_thread(session.bridge.call,'rebuild',config=session.config.model_dump(),actors=specs,destroy_all=session.config.mode!='synchronized')
                    session.actors=_merge_specs(session.actors,specs)
                    skipped=len(session.actors)-len(specs)
                    (session.output/'scene.json').write_text(json.dumps(session.actors,ensure_ascii=False,indent=2))
                    session.status=response.get('status','ready')
                    if skipped:session.event('已跳过 %d 辆离线车（位姿不可用）' % skipped)
                elif action in ['start','reset'] and session.config.mode=='physical':
                    if action=='start':
                        fleet={row['id']:row for row in session.fleet.snapshot()['vehicles']}
                        for actor in session.actors:
                            car=actor_car_name(actor['id'])
                            chosen=algorithm_profile(session.config.model_dump(),actor['id'])
                            controller=chosen.get('selection',{}).get('control')
                            if not controller:
                                continue
                            if car not in session.trackers or not fleet.get(car,{}).get('online'):
                                raise ValueError(car+' 离线，无法确认已申请的物理车控制配置')
                            try:
                                tuning=await asyncio.to_thread(verify_controller,session.trackers[car],fleet[car].get('host'),controller,chosen.get('values',{}).get(controller,{}))
                                session.algorithm_runtime['physical'][car]=tuning
                            except (OSError,ValueError,subprocess.SubprocessError) as exc:
                                session.algorithm_runtime['physical'][car]=dict(error=str(exc))
                                raise ValueError(car+' 控制器配置确认失败：'+str(exc)) from exc
                    if run_video:
                        try:
                            await asyncio.to_thread(session.bridge.call, 'run_camera_start', record_id=run_video['id'], bounds=session.map['bbox'])
                        except (ValueError, OSError) as exc:
                            run_video['camera_error'] = str(exc)
                    session.status='running' if action=='start' else 'ready'
                    session.event('只控物理车模式：CARLA 车辆不参与，已下发给物理车（Rcar1/Rcar2/Rcar3）')
                elif action in ['start','reset']:
                    worker_config = session.config.model_dump()
                    if session.config.mode=='synchronized':
                        if session.tracking():raise ValueError('物理车仍在跟踪，请先停止运行')
                        fleet_rows={v['id']:v for v in session.fleet.snapshot()['vehicles']}
                        ready=[]
                        parked=[]
                        tracking_frames={}
                        scene_by_car = {ACTOR_TO_RIGID_BODY.get(actor['id']): actor for actor in session.actors}
                        scene_cars = set(scene_by_car)
                        for _name in session.trackers:
                            if _name not in scene_cars:
                                continue
                            _t=session.trackers[_name]
                            if not fleet_rows.get(_name,{}).get('online'):
                                session.event(_t.label+' 离线，本次不参与同步','warning');continue
                            if action == 'start' and actor_route_speed(worker_config, scene_by_car[_name]) <= 0.0:
                                parked.append((_name, _t))
                                continue
                            try:_st=await asyncio.to_thread(_t.preflight)
                            except (OSError,ValueError) as exc:
                                session.event(_t.label+' 控制器不可用，本次不参与同步：'+str(exc)[:50],'warning');continue
                            check_start()
                            if action=='start':
                                selected=algorithm_profile(worker_config,scene_by_car[_name]['id'])
                                desired=selected.get('selection',{}).get('control')
                                changes=selected.get('values',{}).get(desired,{})
                                if desired:
                                    try:
                                        confirmed=await asyncio.to_thread(verify_controller,_t,fleet_rows[_name].get('host'),desired,changes)
                                        _st=await asyncio.to_thread(_t.preflight)
                                        session.algorithm_runtime['physical'][_name]=confirmed
                                    except (OSError,ValueError,subprocess.SubprocessError) as exc:
                                        session.algorithm_runtime['physical'][_name]=dict(error=str(exc))
                                        raise ValueError(_name+' 控制器配置确认失败：'+str(exc)) from exc
                                    check_start()
                                validate_controller_speed(_name,_st,worker_config,session.actors)
                                capacity = physical_curvature_in_map(_st.get('wheelbase', .194), _st.get('max_steer_deg', 20.), X_SCALE)
                                actor_id = 'ego' if _t.source == 'virtual' else _t.source
                                worker_config.setdefault('sync_curvature_limits', {})[actor_id] = capacity * _st.get('forward_curvature_gain', 1.)
                                worker_config.setdefault('sync_yaw_rate_limits', {})[actor_id] = _st.get('max_reference_yaw_rate', 1.0)
                                worker_config.setdefault('sync_speed_limits', {})[actor_id] = min(_st.get('max_speed', 1.), _st.get('max_reference_speed', 1.))
                                worker_config['rcar2_map_scale'] = abs(X_SCALE)
                            tracking_frames[_name] = _st.get('tracking_pose_frame')
                            ready.append((_name,_t,_t.reserve()))
                        if not ready and not parked:raise ValueError('没有可用的物理车控制器，请检查车辆是否在线')
                    run_actors=session.actors
                    if session.config.mode=='synchronized':
                        # 离线车辆本次不生成虚拟车，只启动在线的车
                        participants = {name for name,_,_ in ready} | {name for name,_ in parked}
                        candidates = [actor for actor in session.actors if ACTOR_TO_RIGID_BODY.get(actor['id']) in participants]
                        run_actors=aligned_actor_specs(candidates,session.fleet.snapshot(),keep_offline=False)
                        aligned = {ACTOR_TO_RIGID_BODY[actor['id']] for actor in run_actors}
                        ready = [entry for entry in ready if entry[0] in aligned]
                        parked = [entry for entry in parked if entry[0] in aligned]
                        _offline=sorted(scene_cars - aligned - {None})
                        if _offline:session.event('离线车辆不参与本次运行：'+'、'.join(_offline),'warning')
                        if not ready and not parked:
                            raise ValueError('没有有效动捕位姿的车辆')
                        await asyncio.gather(*(asyncio.to_thread(tracker.stop, 'target_speed_zero') for _, tracker in parked))
                        check_start()
                        if action == 'start' and ready:
                            launch_token = session.sync_start_token = uuid4().hex
                            worker_config['sync_start_held'] = True
                    async with session.planning_lock:
                        if session.planning_document:
                            await planning_document()
                        check_start()
                        launch_pending = bool(launch_token)
                        if start_request:
                            worker_config['planning_id'] = start_request['id']
                        if run_video:
                            worker_config.update(run_video_id=run_video['id'], run_video_bounds=session.map['bbox'])
                        response=await asyncio.to_thread(session.bridge.call,action,config=worker_config,actors=run_actors)
                    if action=='start':
                        session.algorithm_runtime['virtual']=response.get('effective_algorithms',{})
                    if run_video:
                        run_video['camera_error'] = response.get('run_video_error')
                    check_start()
                    if session.config.mode=='synchronized':
                        _phase='resetting' if action=='reset' else 'running'
                        _ok=len(parked)
                        armed = []
                        for _name,_t,_ticket in ready:
                            check_start()
                            try:
                                await asyncio.to_thread(_t.activate, _phase, _t.initial_pose(session.snapshot()), _ticket, launch_token, tracking_frames[_name])
                                armed.append((_t,_ticket))
                                _ok+=1
                            except (OSError,ValueError) as exc:
                                if launch_token:
                                    raise ValueError(_t.label+' 握手失败：'+str(exc)) from exc
                                session.event(_t.label+' 未进入跟踪：'+str(exc)[:60],'warning')
                        if not _ok:
                            await session.stop_physical('tracking_start_failed')
                            await asyncio.to_thread(session.bridge.call,'stop')
                            raise ValueError('物理车均未能进入跟踪，请检查车辆控制器')
                        if launch_token:
                            deadline = time.monotonic() + 5.0
                            while True:
                                confirmed = await asyncio.gather(*(asyncio.to_thread(tracker.confirm_start,ticket,launch_token) for tracker,ticket in armed))
                                check_start()
                                if all(confirmed):
                                    break
                                if time.monotonic() >= deadline:
                                    raise ValueError('虚实握手未确认，车辆保持停车')
                                await asyncio.sleep(.05)
                            result = await asyncio.to_thread(session.bridge.call,'sync_hold',timeout=2,hold=False)
                            check_start()
                            if not result.get('resumed') or any(not tracker.enabled or tracker.revision != ticket for tracker,ticket in armed):
                                raise ValueError('虚实同步启动已取消')
                            for tracker,_ in armed:
                                tracker.set_hold(None)
                    session.status=response.get('status','ready')
                else:
                    extra = {k:v for k,v in payload.items() if k != 'action'}
                    if cancelled_request:
                        extra['cancel_planning_id'] = cancelled_request['id']
                    await asyncio.to_thread(session.bridge.call, action, **extra)
                session.event({'start':'实时任务已启动','stop':'车辆受控制动中','reset':'CARLA 车辆正在导航归位','recreate':'场景动态 actor 已销毁，车辆已在起点重新生成'}.get(action,'操作已下发'))
                if action=='start':
                    if payload.get('record_data',True):
                        if run_video:
                            run_video['snapshot'] = session.snapshot()
                            session.run_records.start(session.config.model_dump(), session.actors, session.fleet.snapshot()['vehicles'], video=run_video)
                            run_video = None
                        else:
                            session.run_records.start(session.config.model_dump(), session.actors, session.fleet.snapshot()['vehicles'])
                    session.record_started=True
                    launch_pending=False
                if action == 'stop':
                    session.status = 'stopped'
                if action in ('release','destroy_owned','recreate','reset'):
                    session.finish_run_record(action)
            if stop_record_id:
                session.finish_run_record('user_stop', record_id=stop_record_id)
                stop_record_id = None
            if start_request is session.start_request and start_request is not None:
                session.start_request = None
            return session.state()
        except (ValueError,OSError,KeyError,TypeError) as e:
            if start_request is not None and start_request['cancelled']:
                return {**session.state(), 'status': 'stopped', 'planning_cancelled': True}
            if launch_pending:
                await session.stop_physical('tracking_start_failed')
                try:await asyncio.to_thread(session.bridge.call,'stop',timeout=3)
                except (ValueError,OSError):pass
            raise HTTPException(409,str(e))
        finally:
            if run_video:
                try:
                    await asyncio.to_thread(run_video['stop_camera'], run_video['id'])
                except (OSError, ValueError):
                    pass
                folder = session.run_records.root / run_video['id']
                if not (folder / 'manifest.json').exists():
                    await asyncio.to_thread(shutil.rmtree, folder, ignore_errors=True)
            if start_request is not None and session.start_request is start_request:
                session.start_request = None
            if launch_token and session.sync_start_token == launch_token:
                session.sync_start_token = None
            if stop_record_id:
                try:
                    session.finish_run_record('user_stop', record_id=stop_record_id)
                except OSError:
                    pass
    @app.post('/api/actors')
    async def actors(payload:ActorConfig):
        if session.example.active:raise HTTPException(409,'请先停止正在运行的官方示例')
        if session.source!='live':raise HTTPException(409,'生成 actor 需要连接实时 CARLA，历史记录不会被修改')
        try:result=await asyncio.to_thread(session.bridge.call,'spawn',actor=payload.model_dump())
        except (ValueError,OSError) as e:raise HTTPException(409,str(e))
        session.actors=[a for a in session.actors if a['id']!=payload.id]+[payload.model_dump()];session.event('已生成 '+payload.id);return result
    @app.post('/api/actors/spawn-all')
    async def spawn_all(payload:list[ActorConfig]):
        if session.example.active:raise HTTPException(409,'请先停止正在运行的官方示例')
        if session.source!='live' or not session.connection['connected']:raise HTTPException(409,'请先连接实时 CARLA')
        if session.start_request or session.sync_start_token or session.tracking() or session.snapshot().get('status') in ('running','resetting','stopping','preparing','manual'):
            raise HTTPException(409,'请先停止当前任务再生成场景')
        ids=[a.id for a in payload]
        if not payload or len(ids)!=len(set(ids)) or sum(a.role=='ego' for a in payload)!=1 or not any(a.id=='ego' and a.role=='ego' for a in payload):
            raise HTTPException(422,'场景需要一辆 Rcar1，且车辆编号不可重复')
        full=[a.model_dump() for a in payload];specs=full
        try:
            if session.config.mode in ('synchronized','physical'):specs=aligned_actor_specs(full,session.fleet.snapshot(),include_detected=True)
            result=await asyncio.to_thread(session.bridge.call,'rebuild',config=session.config.model_dump(),actors=specs)
        except (ValueError,OSError) as e:raise HTTPException(409,str(e))
        merged=_merge_specs(full,specs)
        session.actors=merged;session.status='ready'
        (session.output/'scene.json').write_text(json.dumps(merged,ensure_ascii=False,indent=2))
        skipped=len(merged)-len(specs)
        session.event('已在各自起点生成 %d 辆车%s' % (len(specs),('，跳过 %d 辆离线车'%skipped) if skipped else ''))
        return result
    @app.post('/api/scene')
    async def scene(payload:list[ActorConfig]):
        if session.example.active:raise HTTPException(409,'请先停止正在运行的官方示例')
        if session.snapshot().get('status') in ['running','resetting','stopping','preparing','manual']:raise HTTPException(409,'请先停止任务再保存场景')
        ids=[x.id for x in payload]
        if not payload or len(ids)!=len(set(ids)) or sum(x.role=='ego' for x in payload)!=1 or not any(x.id=='ego' and x.role=='ego' for x in payload):raise HTTPException(422,'场景需要一辆Rcar1，且车辆编号不可重复')
        session.actors=[a.model_dump() for a in payload];(session.output/'scene.json').write_text(json.dumps(session.actors,ensure_ascii=False,indent=2))
        session.event('起点与目标点已保存；现有actor位置保持不变');return dict(actors=session.actors)
    @app.post('/api/map')
    async def choose_map(payload:dict=Body(...)):
        if session.example.active:raise HTTPException(409,'请先停止正在运行的官方示例')
        name=payload.get('name','')
        if session.source!='live':raise HTTPException(409,'历史记录绑定原地图，切换地图需要实时连接')
        try:info=await asyncio.to_thread(session.bridge.call,'map',timeout=50,name=name);session.map=info['geometry'] if 'geometry' in info else parse_map(info['opendrive'],info['map']);session.connection['map']=info['map'];session.remember_map()
        except (ValueError,OSError) as e:raise HTTPException(409,str(e))
        session.planning_document=None
        session.event('地图已加载：'+info['map']);return session.map
    @app.post('/api/recording')
    async def recording(payload:dict=Body(...)):
        try:
            if payload.get('enabled'):
                info=session.recorder.start(session.source,session.config.model_dump());session.last_record=None
                session.recorder.write(session.snapshot());session.last_record=(session.source,session.snapshot().get('frame'))
            else:info=session.recorder.stop()
        except ValueError as e:raise HTTPException(409,str(e))
        session.event('已开启物理量记录' if payload.get('enabled') else '记录文件已保存');return info
    @app.post('/api/examples/start')
    async def example_start(payload:dict=Body(...)):
        if session.source!='live':raise HTTPException(409,'请先连接 CARLA，并核对示例版本')
        if session.snapshot().get('status') in ['running','resetting','stopping']:raise HTTPException(409,'请先停止当前车辆任务')
        try:
            item=next((e for e in catalog() if e['id']==payload['id']),None)
            if not item:raise ValueError('未知示例')
            args=dict(payload.get('args',{}));flags={f for a in item['args'] for f in a['flags']}
            for flag,value in [('--host',session.connection['host']),('--port',session.connection['port'])]:
                if flag in flags:args.setdefault(flag,value)
            if '--port' not in flags and session.connection['port']!=2000:raise ValueError('此程序未提供RPC端口参数，请核对源码中的固定连接地址')
            cmd=build_command(payload['id'],args,session.connection.get('server_version',''))
            probe=await asyncio.to_thread(subprocess.run,[cmd[0],'-c','import carla; print(carla.Client("127.0.0.1",2000).get_client_version())'],capture_output=True,text=True,timeout=8)
            if probe.returncode or not probe.stdout.strip().startswith(item['version']):raise ValueError('示例Python环境不匹配，请通过 CARLADT_EXAMPLES_PYTHON 指定安装CARLA '+item['version']+' 的解释器')
            await asyncio.to_thread(session.bridge.call,'release')
            session.example.start(cmd,payload['id'],EXAMPLES_ROOT);session.event('示例已启动：'+payload['id']);return session.example.state()
        except (ValueError,OSError,subprocess.TimeoutExpired) as e:raise HTTPException(409,str(e))
    @app.post('/api/examples/stop')
    async def example_stop():return await asyncio.to_thread(session.example.stop)
    @app.get('/api/files/{relative:path}')
    async def file(relative:str):
        try:return FileResponse(safe_file(session.recorder.root,relative),filename=Path(relative).name)
        except ValueError:raise HTTPException(400,'无效文件路径')
        except FileNotFoundError:raise HTTPException(404,'记录文件不存在')
    @app.get('/api/video')
    async def video(camera:bool=False,run:str|None=None):
        name=run or session.history.run
        if name not in {x['id'] for x in run_list()}:raise HTTPException(404,'实验不存在')
        p=RUNTIME/'history_video'/(name+('-camera' if camera else '')+'.mp4')
        if not p.exists() and name=='p4_c2_final':p=ALGORITHM_ROOT/'data/carla_overtake/p4_c2_final/p4_constrained_sync.mp4'
        if not p.is_file():raise HTTPException(404,'此实验暂无浏览器兼容录像，可运行 scripts/prepare_videos.py 转换本机原始AVI')
        return FileResponse(p,media_type='video/mp4')
    @app.get('/api/videos')
    async def videos():
        folder=RUNTIME/'videos';return [dict(name=p.name,size=p.stat().st_size,url='/api/videos/'+p.name) for p in sorted(folder.glob('*.mp4'),reverse=True)] if folder.exists() else []
    @app.get('/api/videos/{name}')
    async def saved_video(name:str):
        try:return FileResponse(safe_file(RUNTIME/'videos',name),filename=name)
        except (ValueError,FileNotFoundError):raise HTTPException(404,'视频不存在')
    @app.get('/api/report/{name}')
    async def report(name:str):
        if name not in ['p4_sync_results.png','p4_sync_results.pdf','p4_pose_and_safety.png','p4_pose_and_safety.pdf']:raise HTTPException(404)
        return FileResponse(ALGORITHM_ROOT/'data/carla_overtake/p4_comparison_final'/name)
    @app.get('/api/map-image')
    async def map_image():
        p=RUNTIME/'map-native.png'
        if not p.exists():raise HTTPException(404,'当前使用 OpenDRIVE 矢量底图')
        return FileResponse(p)
    @app.get('/api/camera')
    async def camera():
        if session.source!='live':raise HTTPException(409,'当前为历史回放')
        async def frames():
            while session.source=='live':
                try:
                    data=(RUNTIME/'camera.jpg').read_bytes();yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'+data+b'\r\n'
                except OSError:pass
                await asyncio.sleep(.1)
        return StreamingResponse(frames(),media_type='multipart/x-mixed-replace; boundary=frame')
    @app.websocket('/ws')
    async def websocket(ws:WebSocket):
        await ws.accept()
        compact = ws.query_params.get('compact') == '1'
        static_fields = ('reference_path', 'reference_routes', 'planned_starts', 'planned_goals')
        previous = {}
        try:
            while True:
                state = session.state()
                if compact:
                    snapshot = dict(state['snapshot'])
                    for key in static_fields:
                        value = snapshot.get(key)
                        if key in previous and previous[key] == value:
                            snapshot.pop(key, None)
                        else:
                            snapshot[key] = previous[key] = value
                    state['snapshot'] = snapshot
                await ws.send_json(state)
                await asyncio.sleep(.1)
        except (WebSocketDisconnect,RuntimeError):pass
    dist=ROOT/'frontend/dist'
    if dist.exists():app.mount('/',StaticFiles(directory=dist,html=True),name='web')
    return app


app=create_app()
