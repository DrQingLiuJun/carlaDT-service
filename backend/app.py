import asyncio,json,time,subprocess,psutil
from contextlib import asynccontextmanager
from pathlib import Path
from fastapi import FastAPI,HTTPException,WebSocket,WebSocketDisconnect,Body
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
from .coords import display_frame
from .synchronized import aligned_actor_specs
from .physical_tracker import PhysicalTracker
from .algorithms import catalog as algorithm_catalog, normalize as algorithm_normalize, apply_control, apply_formation
from .planning_map import PlanningMapStore
from .run_records import RunRecords
from .record_figures import definitions as record_plot_definitions, figure_bytes
from .speed_limits import target_speed_m_s, validate_controller_speed


def _merge_specs(base,aligned):
    """把按动捕对齐后的位姿写回完整场景，离线车辆保留原有配置不丢失。"""
    by_id={a['id']:a for a in aligned}
    return [by_id.get(a['id'],a) for a in base]
from .server import CarlaServer


class Session:
    def __init__(self,output):
        output.mkdir(parents=True,exist_ok=True);self.output=output;self.config=ConsoleConfig();self.actors=[dict(a) for a in DEFAULT_ACTORS]
        self.history=History();self.cursor=min(16.1,self.history.duration);self.status='ready';self.source='live';self.rate=1.;self.resources={}
        self.trackers={_n:PhysicalTracker(car=_n) for _n in ('Rcar1','Rcar2','Rcar3')};self.physical_tracker=self.trackers['Rcar1'];self.recorder=Recorder(output/'recordings');self.bridge=CarlaBridge(on_snapshot=self.record_live);self.example=ExampleProcess();self.fleet=FleetSource()
        self.run_records=RunRecords(output/'run-records')
        self.record_controller_status={}
        self.record_controller_at=0.
        self.record_started=False
        self.record_status_task=None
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
        return dict(snapshot=snap,status=live_status or self.status,source=self.source,cursor=self.cursor,duration=self.history.duration,
            map_name=self.map['name'],server=self.server_state,connection=self.connection,resources=self.resources,config={**self.config.model_dump(),'algorithms':algorithm_normalize(self.config.algorithms)},revision=self.revision,
            recording=self.recorder.info if self.recorder.active else None,events=self.events[-8:],example=self.example.state(),
            run_recording=dict(self.run_records.info) if self.run_records.active else None,
            native_events=list(self.bridge.events)[-5:],rate=self.rate,fleet=self.fleet.snapshot(),physical_tracking=self.physical_tracker.status(),planning_revision=self.planning_document['revision'] if self.planning_document and self.planning_document['map_name']==self.map['name'] else None)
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
        while True:
            trackers = self.tracking()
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
    @asynccontextmanager
    async def lifespan(app):
        task=asyncio.create_task(session.pump());monitor=asyncio.create_task(session.watch_server())
        tracking_monitor = asyncio.create_task(session.watch_tracking())
        yield
        pending=[task,monitor,tracking_monitor]+([session.attach_task] if session.attach_task else [])
        if session.record_status_task:pending.append(session.record_status_task)
        for job in pending:job.cancel()
        await asyncio.gather(*pending,return_exceptions=True)
        if session.recorder.active:session.recorder.stop()
        session.run_records.stop('service_shutdown')
        if session.tracking():await session.stop_physical('console_shutdown')
        await asyncio.to_thread(session.example.stop);await asyncio.to_thread(session.bridge.close)
    app=FastAPI(title='CARLA DT Console',lifespan=lifespan)
    app.state.session=session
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
    @app.get('/api/run-records/{name}/figure')
    async def run_record_figure(name:str,car:str='Rcar1',group:str='error',format:str='svg',start:float|None=None,end:float|None=None,width:int|None=None,height:int|None=None,download:bool=False,encoded:bool=False,speed_source:str='virtual'):
        import math
        if speed_source not in ('virtual','physical'):
            raise HTTPException(422,'速度数据来源必须为 virtual 或 physical')
        if any(value is not None and (not math.isfinite(value) or value<0.) for value in (start,end)) or (start is not None and end is not None and end<=start):
            raise HTTPException(422,'时间范围无效')
        try:
            info,rows=await asyncio.to_thread(session.run_records.read,name,'all' if group=='pose' else car)
            if group=='pose':rows={name:[row for row in rows if row['car']==name] for name in ('Rcar1','Rcar2','Rcar3')}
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
        if car not in ['Rcar1','Rcar2','Rcar3']:raise HTTPException(400,'请选择 Rcar1、Rcar2 或 Rcar3')
        if action=='enter':
            if session.config.mode=='virtual':raise HTTPException(409,'请先切换到“只控制物理车”或“虚实同步控制”模式再接管物理车')
            row=next((v for v in session.fleet.snapshot()['vehicles'] if v['id']==car),None)
            if not row or not row.get('online'):
                raise HTTPException(409,(row['label'] if row else car)+' 当前不在线，无法接管')
            session.event('已接管 '+(row['label'] if row else car)+' 的键盘控制')
        try:
            result=await asyncio.to_thread(session.fleet.drive,car,payload.get('linear') or 0,payload.get('angular') or 0,payload.get('steer'))
        except ValueError as exc:
            raise HTTPException(502,str(exc))
        if action=='exit':session.event('已结束 '+str(car)+' 的键盘控制')
        return result
    @app.post('/api/config')
    async def config(payload:dict=Body(...)):
        if session.tracking():raise HTTPException(409,'请先停止虚实同步跟踪再修改配置')
        if session.recorder.active:raise HTTPException(409,'请先关闭数据记录再修改配置')
        if (session.source=='recorded' and session.status=='running') or (session.source=='live' and session.snapshot().get('status') in ['running','resetting','stopping','preparing','manual']):raise HTTPException(409,'运行中不能修改配置，请先停止')
        try:new=ConsoleConfig(**{**session.config.model_dump(),**payload})
        except ValidationError as e:raise HTTPException(422,str(e))
        new.algorithms=algorithm_normalize(new.algorithms)
        if new.mode=='synchronized' and session.config.mode!='synchronized':
            if session.source!='live' or not session.connection['connected']:raise HTTPException(409,'请先连接实时 CARLA')
            try:
                specs=aligned_actor_specs(session.actors,session.fleet.snapshot())
                await asyncio.to_thread(session.bridge.call,'rebuild',config=new.model_dump(),actors=specs)
            except (ValueError,OSError) as e:raise HTTPException(409,str(e))
            skipped=len(session.actors)-len(specs)
            session.actors=_merge_specs(session.actors,specs);session.status='ready'
            (session.output/'scene.json').write_text(json.dumps(session.actors,ensure_ascii=False,indent=2))
            session.event('虚实同步已开启，已按实时动捕位置生成 %d 辆车%s' % (len(specs),('（跳过 %d 辆离线车）'%skipped) if skipped else ''))
        session.config=new;session.revision+=1;(session.output/'config.json').write_text(new.model_dump_json(indent=2))
        session.event('实验配置已保存，将在下次启动时生效');return dict(config=new.model_dump(),revision=session.revision)
    @app.post('/api/algorithms/apply')
    async def algorithms_apply(payload:dict=Body(...)):
        category=payload.get('category')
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
        """浏览器 WebRTC 握手：{car, sdp, type} -> {sdp, type}"""
        from . import camera_relay
        car = payload.get('car') or 'Rcar1'
        sdp = payload.get('sdp')
        kind = payload.get('type') or 'offer'
        if not sdp:
            raise HTTPException(400, '缺少 sdp')
        try:
            pc, answer_sdp, answer_type = await camera_relay.create_answer(sdp, kind, car)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        session._camera_pcs = getattr(session, '_camera_pcs', [])
        session._camera_pcs.append(pc)
        session._camera_pcs = session._camera_pcs[-4:]
        return dict(sdp=answer_sdp, type=answer_type)

    @app.get('/api/car-camera/{car}.mjpg')
    def car_camera_stream(car: str):
        """MJPEG 兜底通道（浏览器不支持/连不上 WebRTC 时使用）。"""
        from . import camera_relay
        feed = camera_relay.get_feed(car)
        if feed is None:
            raise HTTPException(404, '未知车辆：' + car)

        def gen():
            import time as _t
            last = None
            shown = 0.0
            while True:
                feed.touch()
                data = feed.latest
                # 有新帧就发新帧；断流时重复最后一帧，页面保持有画面而不是空白
                if data is not None and (data is not last or _t.time() - shown > 1.0):
                    last = data
                    shown = _t.time()
                    yield (b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                           + str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
                _t.sleep(0.05)

        return StreamingResponse(gen(), media_type='multipart/x-mixed-replace; boundary=frame')

    @app.get('/api/camera/status')
    async def camera_status():
        from . import camera_relay
        return camera_relay.status()

    @app.post('/api/command')
    async def command(payload:dict=Body(...)):
        action=payload.get('action')
        if action not in ['start','stop','reset','seek','source','rate','select_run','manual','release','camera','video','destroy_owned','recreate']:raise HTTPException(400,'未知操作')
        created_record=False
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
                    if session.cursor>=session.history.duration:session.cursor=0
                    session.status='running';session.event('开始历史回放（非实时控制）')
                elif action=='stop':session.status='stopped';session.event('历史回放已停止')
                elif action=='reset':session.cursor=0;session.status='ready';session.event('历史回放已返回首帧；未移动车辆')
                elif action=='seek':session.cursor=max(0,min(session.history.duration,float(payload['t'])))
                else:raise ValueError('此操作需要连接实时 CARLA')
            else:
                if action=='start':
                    if session.snapshot().get('status') in ('running','resetting','stopping','preparing','manual'):
                        raise ValueError('请先停止当前运行')
                    if payload.get('record_data',True):
                        session.run_records.start(session.config.model_dump(),session.actors)
                        created_record=True
                    session.record_started=False
                    session.record_controller_status={}
                    session.record_controller_at=0.
                    if session.record_status_task:session.record_status_task.cancel()
                    session.record_status_task=None
                if action in ('stop','release','destroy_owned','recreate') and (session.config.mode=='synchronized' or session.tracking()):
                    await session.stop_physical('console_'+action)
                if session.example.active:raise ValueError('示例正在独占运行，请先停止示例')
                if action=='recreate':
                    specs=aligned_actor_specs(session.actors,session.fleet.snapshot()) if session.config.mode=='synchronized' else session.actors
                    response=await asyncio.to_thread(session.bridge.call,'rebuild',config=session.config.model_dump(),actors=specs,destroy_all=session.config.mode!='synchronized')
                    skipped=len(session.actors)-len(specs)
                    session.actors=_merge_specs(session.actors,specs)
                    (session.output/'scene.json').write_text(json.dumps(session.actors,ensure_ascii=False,indent=2))
                    session.status=response.get('status','ready')
                    if skipped:session.event('已跳过 %d 辆离线车（位姿不可用）' % skipped)
                elif action in ['start','reset'] and session.config.mode=='physical':
                    session.status='running' if action=='start' else 'ready'
                    session.event('只控物理车模式：CARLA 车辆不参与，已下发给物理车（Rcar1/Rcar2/Rcar3）')
                elif action in ['start','reset']:
                    if session.config.mode=='synchronized':
                        if session.tracking():raise ValueError('物理车仍在跟踪，请先停止运行')
                        fleet_rows={v['id']:v for v in session.fleet.snapshot()['vehicles']}
                        ready=[]
                        for _name in ('Rcar1','Rcar2','Rcar3'):
                            _t=session.trackers[_name]
                            if not fleet_rows.get(_name,{}).get('online'):
                                session.event(_t.label+' 离线，本次不参与同步','warning');continue
                            try:_st=await asyncio.to_thread(_t.preflight)
                            except (OSError,ValueError) as exc:
                                session.event(_t.label+' 控制器不可用，本次不参与同步：'+str(exc)[:50],'warning');continue
                            if action=='start':validate_controller_speed(_name,_st,session.config.model_dump(),session.actors)
                            ready.append((_name,_t,_t.reserve()))
                        if not ready:raise ValueError('没有可用的物理车控制器，请检查车辆是否在线')
                    run_actors=session.actors
                    if session.config.mode=='synchronized':
                        # 离线车辆本次不生成虚拟车，只启动在线的车
                        run_actors=aligned_actor_specs(session.actors,session.fleet.snapshot(),keep_offline=False)
                        _offline=[_n for _n in ('Rcar1','Rcar2','Rcar3') if not {v['id']:v for v in session.fleet.snapshot()['vehicles']}.get(_n,{}).get('online')]
                        if _offline:session.event('离线车辆不参与本次运行：'+'、'.join(_offline),'warning')
                    async with session.planning_lock:
                        if session.planning_document:
                            await planning_document()
                        response=await asyncio.to_thread(session.bridge.call,action,config=session.config.model_dump(),actors=run_actors)
                    if session.config.mode=='synchronized':
                        _phase='resetting' if action=='reset' else 'running'
                        _ok=0
                        for _name,_t,_ticket in ready:
                            try:
                                if action=='start' and target_speed_m_s(_name,session.config.model_dump(),session.actors)<=0.0:
                                    await asyncio.to_thread(_t.stop,'target_speed_zero')
                                    _ok+=1
                                    continue
                                await asyncio.to_thread(_t.activate,_phase,_t.initial_pose(session.snapshot()),_ticket)
                                _ok+=1
                            except (OSError,ValueError) as exc:
                                session.event(_t.label+' 未进入跟踪：'+str(exc)[:60],'warning')
                        if not _ok:
                            await session.stop_physical('tracking_start_failed')
                            await asyncio.to_thread(session.bridge.call,'stop')
                            raise ValueError('物理车均未能进入跟踪，请检查车辆控制器')
                    session.status=response.get('status','ready')
                else:await asyncio.to_thread(session.bridge.call,action,**{k:v for k,v in payload.items() if k!='action'})
                session.event({'start':'实时任务已启动','stop':'车辆受控制动中','reset':'CARLA 车辆正在导航归位','recreate':'场景动态 actor 已销毁，车辆已在起点重新生成'}.get(action,'操作已下发'))
                if action=='start':session.record_started=True
                if action == 'stop':
                    session.status = 'stopped'
                if action in ('release','destroy_owned','recreate','reset'):
                    session.finish_run_record(action)
            if stop_record_id:
                session.finish_run_record('user_stop', record_id=stop_record_id)
                stop_record_id = None
            return session.state()
        except (ValueError,OSError,KeyError,TypeError) as e:
            if created_record and session.run_records.active:
                session.run_records.stop('start_failed')
            raise HTTPException(409,str(e))
        finally:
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
        ids=[a.id for a in payload]
        if not payload or len(ids)!=len(set(ids)) or sum(a.role=='ego' for a in payload)!=1 or not any(a.id=='ego' and a.role=='ego' for a in payload):
            raise HTTPException(422,'场景需要一辆 Rcar1，且车辆编号不可重复')
        full=[a.model_dump() for a in payload];specs=full
        try:
            if session.config.mode=='synchronized':specs=aligned_actor_specs(full,session.fleet.snapshot())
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
        session.event('起终点已保存；现有actor位置保持不变');return dict(actors=session.actors)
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
        try:
            while True:
                await ws.send_json(session.state());await asyncio.sleep(.1)
        except (WebSocketDisconnect,RuntimeError):pass
    dist=ROOT/'frontend/dist'
    if dist.exists():app.mount('/',StaticFiles(directory=dist,html=True),name='web')
    return app


app=create_app()
