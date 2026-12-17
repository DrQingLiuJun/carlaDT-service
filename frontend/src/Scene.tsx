import {mapCoordinates} from './mapCoordinates';
import {useEffect,useRef,useState} from 'react';
import type {DragEvent} from 'react';
import {Box,CarFront,ChevronRight,Flag,MapPin,Plus,Save,Waypoints,Upload,Check,GripVertical,Pencil,Trash2,X} from 'lucide-react';
import {Bootstrap,State,Trace,ActorConfig,FleetVehicle,TargetPose,targetPoses} from './types';
import {Panel,Pill,C,carName} from './components';
import {MapView} from './MapView';
import {VehicleEnrollment} from './VehicleEnrollment';
import {api} from './api';
import {ObstacleList,ObstacleInspector,useObstacleEditor} from './ObstacleEditor';
import './scene-targets.css';

function withTargets(actor:ActorConfig,goals:TargetPose[]):ActorConfig{
 const last=goals[goals.length-1]??actor;
 return {...actor,goals,goal_x:last.x,goal_y:last.y,goal_yaw:last.yaw};
}

export default function Scene({boot,state,traces,reload,notify}:{boot:Bootstrap;state:State;traces:Trace[];reload:()=>Promise<void>;notify:(m:string,error?:boolean)=>void}){
 const [actors,setActors]=useState<ActorConfig[]>(()=>[...boot.actors,...(boot.mocap_actor_drafts??[])]);const [selected,setSelected]=useState('ego'),[pick,setPick]=useState<string|null>(null),[mapName,setMapName]=useState(boot.map.name),[pending,setPending]=useState(false);
 useEffect(()=>{
    const drafts=state.mocap_actor_drafts;
    if(!drafts?.length)return;
    setActors(previous=>{
        const ids=new Set(previous.map(actor=>actor.id));
        const added=drafts.filter(actor=>!ids.has(actor.id));
        return added.length?[...previous,...added]:previous;
    });
 },[state.mocap_actor_drafts]);
 const [editingMap,setEditingMap]=useState(false);
 const [enrolling,setEnrolling]=useState(false);
 const [editingVehicle,setEditingVehicle]=useState<FleetVehicle|null>(null);
 const [dragging,setDragging]=useState<string|null>(null);
 const [dropTarget,setDropTarget]=useState<string|null>(null);
 const [reordering,setReordering]=useState(false);
 const [localOrder,setLocalOrder]=useState<Record<string,string[]>>({});
 const [selectedPhysical,setSelectedPhysical]=useState<string|null>(null);
 const [targetId,setTargetId]=useState<string|null>(null);
 const targetList=useRef<HTMLOListElement>(null);
 useEffect(()=>{
  const list=targetList.current, row=list?.querySelector('.is-selected');
  if(!list||!row)return;
  const viewport=list.getBoundingClientRect(), bounds=row.getBoundingClientRect();
  if(bounds.top<viewport.top)list.scrollTop+=bounds.top-viewport.top;
  else if(bounds.bottom>viewport.bottom)list.scrollTop+=bounds.bottom-viewport.bottom;
 },[targetId]);
 const canEnroll=state.config.mode==='physical'||state.config.mode==='synchronized';
 const liveFleet=state.snapshot.physical_fleet??state.fleet?.vehicles??boot.fleet?.vehicles??[];
 const registered=canEnroll?liveFleet.filter(v=>v.registered&&!actors.some(actor=>carName(actor.id)===v.id)):[];
 const physical=registered.find(v=>v.id===selectedPhysical);
 useEffect(()=>{
    if(!selectedPhysical)return;
    const actor=actors.find(item=>carName(item.id)===selectedPhysical);
    if(actor){setSelected(actor.id);setSelectedPhysical(null)}
 },[selectedPhysical,actors]);
 const byCar=new Map(liveFleet.map(v=>[v.id,v]));
 const group=canEnroll?'physical':'virtual';
 const order=localOrder[group]??state.fleet?.scene_order?.[group]??boot.fleet?.scene_order?.[group]??[];
 const ranks=new Map(order.map((id,index)=>[id,index]));
 const objects=[
    ...actors.map(actor=>{
        const vehicle=canEnroll?byCar.get(carName(actor.id)):undefined;
        return {key:vehicle?'vehicle:'+vehicle.id:'actor:'+actor.id,id:actor.id,
            label:vehicle?.label??carName(actor.id),
            detail:vehicle?.host??actor.blueprint.split('.').slice(1).join(' '),
            physical:false,vehicle};
    }),
    ...registered.map(vehicle=>({key:'vehicle:'+vehicle.id,id:vehicle.id,
        label:vehicle.label,detail:vehicle.host??'',physical:true,vehicle})),
 ].sort((a,b)=>(ranks.get(a.key)??Infinity)-(ranks.get(b.key)??Infinity));

 function choosePose(object:{id:string;physical:boolean}){
    setPick(null);
    setTargetId(null);
    if(object.physical)setSelectedPhysical(object.id);
    else {setSelectedPhysical(null);setSelected(object.id)}
 }
 async function reorder(event:DragEvent<HTMLElement>, target:string){
    event.preventDefault();
    const source=event.dataTransfer.getData('text/plain');
    setDragging(null);
    setDropTarget(null);
    if(!source||source===target||reordering)return;
    const ids=objects.map(object=>object.key);
    const origin=ids.indexOf(source),destination=ids.indexOf(target);
    if(origin<0||destination<0)return;
    ids.splice(origin,1);
    ids.splice(destination,0,source);
    setLocalOrder(previous=>({...previous,[group]:ids}));
    setReordering(true);
    try{
        await api('/fleet/scene-order',{group,order:ids});
        await reload();
    }catch(error){
        notify((error as Error).message,true);
    }finally{
        setLocalOrder(previous=>{const next={...previous};delete next[group];return next});
        setReordering(false);
    }
 }
 const mapEdit=useObstacleEditor(boot.planning_map,pending||!state.connection.connected||['running','resetting','stopping','manual','preparing'].includes(state.status),notify,reload);
 const a=actors.find(x=>x.id===selected)||actors[0];const set=(key:keyof ActorConfig,value:unknown)=>setActors(all=>all.map(x=>x.id===a.id?{...x,[key]:value}:x));
 const goals=targetPoses(a), activeGoal=goals.find(point=>point.id===targetId);
 function selectTarget(id:string|null){setTargetId(id===targetId?null:id);setPick(null)}
 function updateTargets(change:(points:TargetPose[])=>TargetPose[]){
  setActors(all=>all.map(item=>item.id===a.id?withTargets(item,change(targetPoses(item))):item));
 }
 function setTargetPose(patch:Partial<TargetPose>){
  updateTargets(points=>points.map(point=>point.id===targetId?{...point,...patch}:point));
 }
 function onMapPose(x:number,y:number,yaw:number){
  const pose={x:Number(x.toFixed(2)),y:Number(y.toFixed(2)),yaw:Number(yaw.toFixed(1))};
  if(pick==='start')setActors(all=>all.map(item=>item.id===a.id?{...item,...pose}:item));
  else if(pick==='goal'&&activeGoal)setTargetPose(pose);
  else if(pick==='goal'&&goals.length<100){
   const id='target-'+Array.from(crypto.getRandomValues(new Uint32Array(3)),n=>n.toString(16)).join('-');
   updateTargets(points=>[...points,{id,...pose}]);setTargetId(id);
  }
  setPick(null);
 }
 // 地图(CARLA)坐标 <-> 动捕坐标：界面显示与编辑用动捕，存储仍是 CARLA
 const co=boot.coords;
 const {toX,toY,fromX:tx,fromY:ty}=mapCoordinates(co);
 const fx=(x:number)=>co?Number(toX(x).toFixed(2)):x;
 const fy=(y:number)=>co?Number(toY(y).toFixed(2)):y;
 const fh=(h:number)=>co?Number((h*co.y_sign).toFixed(1)):h;
 const th=(v:number)=>co?v*co.y_sign:v;
 const SCALE=Math.abs(co?co.x_scale:15.5); // 实物 m/s × 3.6 × SCALE = CARLA km/h
 const MAXV=1;
 const [egoSpeed,setEgoSpeed]=useState(Number((state.config.speed_kmh/3.6/SCALE).toFixed(3)));
 useEffect(()=>{setEgoSpeed(Number((state.config.speed_kmh/3.6/SCALE).toFixed(3)))},[state.config.speed_kmh,SCALE]);
 async function commitEgo(){const kmh=Number((Math.max(0,Math.min(MAXV,egoSpeed))*3.6*SCALE).toFixed(6));if(Math.abs(kmh-state.config.speed_kmh)<.000001)return;
  try{await api('/config',{speed_kmh:kmh});await reload();notify('Rcar1巡航速度已更新为 '+egoSpeed+' m/s（实物）')}catch(e){notify((e as Error).message,true)}}
 const blueprints=[...new Set([a.blueprint,...(state.connection.blueprints?.map(b=>b.id)??['vehicle.nissan.patrol_2021','vehicle.tesla.model3','vehicle.audi.tt','vehicle.lincoln.mkz_2020','vehicle.mercedes.coupe_2020'])])];
 async function applyScene(){try{await api('/scene',actors);await reload();notify('场景已保存')}catch(e){notify((e as Error).message,true)}}
 async function spawn(){setPending(true);try{await api('/actors/spawn-all',actors);await reload();const b=await api<Bootstrap>('/bootstrap');setActors(b.actors);notify('全部车辆已在各自起点生成')}catch(e){notify((e as Error).message,true)}finally{setPending(false)}}
 async function loadMap(){setPending(true);try{await api('/map',{name:mapName});await reload();notify('地图加载完成')}catch(e){notify((e as Error).message,true)}finally{setPending(false)}}
 function add(){let n=1;while(actors.some(x=>x.id==='obstacle-'+n))n++;const id='obstacle-'+n;setActors([...actors,{id,x:0,y:-60,z:.5,yaw:90,goal_x:0,goal_y:20,goal_yaw:90,speed_kmh:3.6,start_delay_s:0,behavior:'route',blueprint:'vehicle.tesla.model3',role:'obstacle'}]);choosePose({id,physical:false})}
 function save(){const blob=new Blob([JSON.stringify({map:mapName,actors,config:state.config},null,2)],{type:'application/json'});const u=URL.createObjectURL(blob);const el=document.createElement('a');el.href=u;el.download='carla-scene.json';el.click();URL.revokeObjectURL(u);notify('场景配置已导出')}
 async function importScene(file?:File){
  if(!file)return;
  try{
   const scene=JSON.parse(await file.text());
   if(typeof scene.map!=='string'||!scene.map)throw new Error('缺少地图名称');
   const items:ActorConfig[]=scene.actors;
   if(!Array.isArray(items)||!items.length||items.some(x=>!x||typeof x.id!=='string'||typeof x.blueprint!=='string'||!x.blueprint.startsWith('vehicle.')||!['ego','obstacle'].includes(x.role)||!['route','constant','stationary'].includes(x.behavior)||![x.x,x.y,x.z,x.yaw,x.speed_kmh,x.start_delay_s??0].every(Number.isFinite)))throw new Error('场景格式不正确');
   if(new Set(items.map(x=>x.id)).size!==items.length||items.filter(x=>x.role==='ego').length!==1||!items.some(x=>x.role==='ego'&&x.id==='ego'))throw new Error('车辆编号或角色不正确');
   const imported=items.map(actor=>{
    const points=targetPoses(actor);
    if(!Array.isArray(points)||points.length>100||points.some(point=>!point||typeof point.id!=='string'||!point.id||point.id.length>64||![point.x,point.y,point.yaw].every(Number.isFinite))||new Set(points.map(point=>point.id)).size!==points.length)throw new Error(carName(actor.id)+' 目标点格式不正确');
    return withTargets(actor,points);
   });
   setActors(imported);choosePose({id:imported[0].id,physical:false});setMapName(scene.map);notify('已载入场景');
  }catch(error){notify((error as Error).message,true)}
 }
 return <div className="page-fill scene-page">
 {(enrolling||editingVehicle)&&<VehicleEnrollment vehicle={editingVehicle} onClose={()=>{
    setEnrolling(false);setEditingVehicle(null)
 }} onSaved={vehicle=>{
    setEnrolling(false);
    setEditingVehicle(null);
    if(vehicle.deleted&&selectedPhysical===vehicle.id)setSelectedPhysical(null);
    if(!editingVehicle)setSelectedPhysical(vehicle.id);
    setPick(null);
    const partial=['needs_ros','needs_package','failed'].includes(vehicle.mocap_setup??'');
    if(vehicle.provision_error)notify(vehicle.label+' 已建档。'+vehicle.provision_error,true);
    else notify(vehicle.deleted?'车辆已删除':vehicle.label+(partial?' 已保存，动捕接收待配置':' 已保存'));
    void reload().catch(error=>notify(error.message,true));
 }}/>}

 <div className="page-title"><div><h1>场景编排</h1></div><div className="page-title-actions"><button className="primary" onClick={applyScene}><Check size={16}/>保存场景</button><button onClick={save}><Save size={16}/>导出场景</button><label className="button-file"><Upload size={16}/>载入场景<input type="file" accept="application/json" onChange={e=>{void importScene(e.target.files?.[0]);e.target.value=''}}/></label></div></div>
 <div className="scene-toolbar"><label>地图<select value={mapName} onChange={e=>setMapName(e.target.value)}>{(state.connection.available_maps||boot.maps).map(m=><option key={m}>{m}</option>)}</select></label><button onClick={loadMap} disabled={pending}>加载地图</button><button className="primary" disabled={pending||!state.connection.connected||['running','resetting','stopping','manual'].includes(state.status)} onClick={spawn}><Plus size={16}/>{pending?'正在处理…':'生成全部车辆'}</button><button disabled={pending||!state.connection.connected} onClick={async()=>{try{await api('/command',{action:'destroy_owned'});await reload();notify('本控制台车辆已清理')}catch(e){notify((e as Error).message,true)}}}>清理本控制台车辆</button><span className="divider"/><div className="scene-map-tabs"><button className={!editingMap?"active":""} onClick={()=>setEditingMap(false)}>车辆位姿</button><button className={editingMap?"active":""} onClick={()=>{setEditingMap(true);setPick(null)}}>障碍区域</button></div><Pill>{state.connection.connected?'实时场景':'离线编辑'}</Pill><span className="subtle">{state.config.mode==='synchronized'?'按实时动捕位置与航向生成，保持驻车等待启动':'统一生成至各车起点，保持驻车等待启动'}</span></div>
 <div className="scene-grid">{editingMap?<ObstacleList edit={mapEdit}/>:<Panel title="场景对象" icon={<Box size={17}/>} action={<button className="icon-button" aria-label="添加车辆" onClick={()=>{if(canEnroll)setEnrolling(true);else add()}}><Plus size={17}/></button>}><div className="actor-list scene-order-list">{objects.map(object=>
 <div className={'scene-order-row'+(object.key===dropTarget?' scene-drop-target':'')} key={object.key}
  onDragOver={event=>{if(dragging&&!reordering){event.preventDefault();setDropTarget(object.key)}}}
  onDrop={event=>void reorder(event,object.key)}>
  <span draggable={!reordering} className="scene-drag-handle" title="拖动调整顺序"
   onDragStart={event=>{event.dataTransfer.effectAllowed='move';event.dataTransfer.setData('text/plain',object.key);setDragging(object.key)}}
   onDragEnd={()=>{setDragging(null);setDropTarget(null)}}><GripVertical size={16}/></span>
  <button className={'actor-item '+((object.physical?selectedPhysical===object.id:!physical&&a.id===object.id)?'selected':'')}
   onClick={()=>choosePose(object)}>
   <span className="actor-icon" style={{color:object.vehicle?C.physical:C.virtual}}><CarFront size={20}/></span>
   <span><strong>{object.label}</strong><small>{object.detail}</small></span>
   <ChevronRight size={14}/>
  </button>
  {object.vehicle?.host&&<button className="scene-pose-button" onClick={()=>setEditingVehicle(object.vehicle!)}
      title="车端设置" aria-label={object.label+' 车端设置'}><Pencil size={15}/></button>}
 </div>)}</div></Panel>}
 <Panel className="map-panel" title="场景地图" icon={<Waypoints size={17}/>} action={<Pill>{objects.length} 个对象</Pill>}><MapView map={boot.map} planningMap={boot.planning_map} obstacleEditor={editingMap?mapEdit.editor:undefined} snapshot={state.snapshot} traces={traces} actors={actors} mode={state.config.mode} coords={boot.coords} selectedActorId={selected} selectedTargetId={activeGoal?.id} pick={editingMap||physical?null:pick} onPick={onMapPose} pickYaw={pick==='goal'?(activeGoal??goals[goals.length-1]??a).yaw:a.yaw}/></Panel>
 {editingMap?<ObstacleInspector edit={mapEdit} coords={boot.coords}/>:physical?
 <Panel title={physical.label+' 属性'} icon={<CarFront size={17}/>} action={<Pill tone={physical.online?'green':undefined}>{physical.online?'在线':'离线'}</Pill>}>
  <div className="inspector vehicle-details">
   <label>车端 IP<output>{physical.host}</output></label>
   <label>动捕刚体话题<output>{physical.pose_topic}</output></label>
   <label>动捕位姿<output>{physical.pose_valid?'正在接收':'等待数据'}</output></label>
  </div>
 </Panel>:<Panel className="scene-vehicle-panel" title={carName(a.id)+' 属性'} icon={<CarFront size={17}/>}><div className="inspector scene-vehicle-inspector">
 <label>车辆蓝图<select value={a.blueprint} onChange={e=>set('blueprint',e.target.value)}>{blueprints.map(x=><option key={x}>{x}</option>)}</select></label>
 {a.role==='ego'?<label>目标速度 / m/s<input aria-label="Rcar1速度" type="number" min={0} max={MAXV} step=".01" value={egoSpeed} onChange={e=>setEgoSpeed(Math.max(0,Math.min(MAXV,Number(e.target.value))))} onBlur={commitEgo} onKeyDown={e=>{if(e.key==='Enter')(e.target as HTMLInputElement).blur()}}/></label>:<label>目标速度 / m/s<input aria-label={carName(a.id)+'速度'} type="number" min={0} max={MAXV} step=".01" value={Number((a.speed_kmh/3.6/SCALE).toFixed(3))} onChange={e=>set('speed_kmh',Number((Math.max(0,Math.min(MAXV,Number(e.target.value)))*3.6*SCALE).toFixed(6)))}/></label>}
 <label title="从本次运行开始计时；到达设定时间后立即开始行驶">启动延迟 / s<input aria-label={carName(a.id)+'启动延迟'} type="number" min={0} max={300} step=".5" value={a.start_delay_s??0} onChange={e=>set('start_delay_s',Math.max(0,Math.min(300,Number(e.target.value)||0)))}/></label>
 <div className="form-section-title"><MapPin size={16}/>起点位姿<button aria-pressed={pick==='start'} onClick={()=>setPick(pick==='start'?null:'start')}>地图拖拽设定位姿</button></div>
 <div className="field-row pose-goal-row"><label>X / m<input aria-label="起点X" type="number" value={fx(a.x)} step=".05" onChange={e=>set('x',tx(Number(e.target.value)))}/></label><label>Y / m<input aria-label="起点Y" type="number" value={fy(a.y)} step=".05" onChange={e=>set('y',ty(Number(e.target.value)))}/></label><label>航向 / °<input aria-label="起点航向" type="number" value={fh(a.yaw)} step="1" onChange={e=>set('yaw',th(Number(e.target.value)))}/></label></div>
 <section className="scene-targets" aria-label="目标点位姿">
  <div className="form-section-title scene-target-heading"><Flag size={16}/><h3>目标点位姿</h3><span className="scene-target-count" aria-live="polite">{goals.length} 个</span></div>
  <div className="scene-target-actions">
   <button aria-pressed={pick==='goal'} disabled={!activeGoal&&goals.length>=100} onClick={()=>setPick(pick==='goal'?null:'goal')}>{activeGoal?<MapPin size={15}/>:<Plus size={15}/>}地图拖拽设定位姿</button>
   {activeGoal&&<button className="icon-button" title="取消选中目标点" aria-label="取消选中目标点" onClick={()=>selectTarget(null)}><X size={16}/></button>}
  </div>
  {activeGoal&&<div className="field-row pose-goal-row">
   <label>X / m<input aria-label="目标点X" type="number" value={fx(activeGoal.x)} step=".05" onChange={e=>setTargetPose({x:tx(Number(e.target.value))})}/></label>
   <label>Y / m<input aria-label="目标点Y" type="number" value={fy(activeGoal.y)} step=".05" onChange={e=>setTargetPose({y:ty(Number(e.target.value))})}/></label>
   <label>航向 / °<input aria-label="目标点航向" type="number" value={fh(activeGoal.yaw)} step="1" onChange={e=>setTargetPose({yaw:th(Number(e.target.value))})}/></label>
  </div>}
  <ol className="scene-target-list" ref={targetList} aria-label="目标点列表">
   {goals.map((point,i)=>{
    const name=`${carName(a.id)} 目标点 ${i+1}`;
    return <li key={point.id} className={'scene-target-row'+(targetId===point.id?' is-selected':'')}>
     <button className="scene-target-entry" aria-pressed={targetId===point.id} aria-label={name} onClick={()=>selectTarget(point.id)}>
      <Flag size={14} aria-hidden="true"/><span><strong>{name}</strong><small>({fx(point.x).toFixed(2)}, {fy(point.y).toFixed(2)}) m · {fh(point.yaw).toFixed(1)}°</small></span>
     </button>
     <button className="icon-button scene-target-delete" title={'删除 '+name} aria-label={'删除 '+name} onClick={()=>{updateTargets(points=>points.filter(item=>item.id!==point.id));if(targetId===point.id)selectTarget(null)}}><Trash2 size={16}/></button>
    </li>;
   })}
  </ol>
  {!goals.length&&<p className="subtle">暂无目标点</p>}
 </section>
 </div></Panel>}</div></div>
}
