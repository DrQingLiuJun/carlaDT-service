import {useEffect,useRef,useState} from 'react';
import {Camera as CameraIcon,Keyboard,Navigation,Video,VideoOff,AlertCircle,CarFront,MousePointer2} from 'lucide-react';
import {Bootstrap,State} from './types';
import {Panel,Pill,Tabs,Empty,C} from './components';
import {Camera} from './Overview';
import {api,format} from './api';

// 与车上 yahboom_keyboard 保持同一套语义：速度 m/s、角速度 rad/s、线速度上限 1.0 m/s
// 虚拟车模式：显示编号映射到场景里的 CARLA actor ID。
const STANDARD_CAR_LABELS:Record<string,string>={ego:'Rcar1','obstacle-1':'Rcar2','obstacle-2':'Rcar3'};
const carLabelForActor=(id:string)=>STANDARD_CAR_LABELS[id]??(/^Rcar\d+$/.test(id)?id:null);
const TURN_RATE=1.0;
const MAX_STEER_DEG=30;          // 前轮最大转角（度）
const SPEED_LIMIT=1.0;
let virtualCameraRequest:Promise<unknown>=Promise.resolve();

export default function Driving({boot,state,notify}:{boot:Bootstrap;state:State;notify:(m:string,e?:boolean)=>void}){
 const physical=state.config.mode==='physical';
 const fleet=state.snapshot.physical_fleet??state.fleet?.vehicles??boot.fleet?.vehicles??[];
 const virtualVehicles=boot.actors.flatMap(actor=>{const carId=carLabelForActor(actor.id);return carId?[{carId,actorId:actor.id}]:[]}).sort((a,b)=>Number(a.carId.slice(4))-Number(b.carId.slice(4)));
 const carlaActorByCar=Object.fromEntries(virtualVehicles.map(vehicle=>[vehicle.carId,vehicle.actorId]));
 // 受控对象：虚拟 CARLA 车 或 物理车
 const [kind,setKind]=useState<'virtual'|'physical'>(physical?'physical':'virtual');
 const [tab,setTab]=useState('cockpit'),[captured,setCaptured]=useState(false),[view,setView]=useState('follow');
 const [cameraEnabled,setCameraEnabled]=useState(false);
 const [carId,setCarId]=useState('Rcar1'),[speed,setSpeed]=useState(0.3),[turnRate,setTurnRate]=useState(TURN_RATE),[applied,setApplied]=useState<{linear:number;angular:number;steer:number}>({linear:0,angular:0,steer:0});
 const [taken,setTaken]=useState<'virtual'|'physical'>('virtual');
 const [gear,setGear]=useState<1|-1>(1);   // 1=前进挡  -1=倒挡（Q 切换）
 const gearRef=useRef(gear);
 useEffect(()=>{gearRef.current=gear},[gear]);
 const keys=useRef(new Set<string>()),timer=useRef<ReturnType<typeof setInterval>|null>(null);
 const speedRef=useRef(speed),turnRef=useRef(turnRate),prevKind=useRef(kind);
 useEffect(()=>{speedRef.current=speed},[speed]);
 useEffect(()=>{turnRef.current=turnRate},[turnRate]);

 const release=()=>{
   // 只改状态：真正的"停车"由下面的 effect 清理统一发送，避免重复下发
   keys.current.clear();setCaptured(false);setApplied({linear:0,angular:0,steer:0});
 };

 // 切换控制模式时自动退出键盘控制
 useEffect(()=>{if(prevKind.current!==kind){prevKind.current=kind;if(captured)release()}},[kind]); // eslint-disable-line

 const physicalVehicle=fleet.find(v=>v.id===carId);
 useEffect(()=>{
  if(kind!=='physical'||physicalVehicle)return;
  if(captured)release();
  const next=fleet[0]?.id??'';
  if(carId!==next)setCarId(next);
 },[kind,physicalVehicle,fleet,carId,captured]);

 useEffect(()=>{
  if(!captured)return;
  const down=(e:KeyboardEvent)=>{if((e.target as HTMLElement).matches('input,select,textarea'))return;
    if(['w','a','s','d',' ','arrowup','arrowdown','arrowleft','arrowright'].includes(e.key.toLowerCase())){e.preventDefault();keys.current.add(e.key.toLowerCase())}
    if(e.key.toLowerCase()==='q'&&!e.repeat){e.preventDefault();setGear(g=>g===1?-1:1)}
    if(e.key==='Escape')release()};
  const up=(e:KeyboardEvent)=>keys.current.delete(e.key.toLowerCase());
  const blur=()=>release();
  const focus=(e:FocusEvent)=>{if((e.target as HTMLElement).matches('input,select,textarea'))release()};
  window.addEventListener('keydown',down);window.addEventListener('keyup',up);window.addEventListener('blur',blur);window.addEventListener('focusin',focus);
  const tick=()=>{
   const k=keys.current;
   if(taken==='physical'){
    const fwd=k.has('w')||k.has('arrowup'),back=k.has('s')||k.has('arrowdown');
    const left=k.has('a')||k.has('arrowleft'),right=k.has('d')||k.has('arrowright');
    const stop=k.has(' ');
    const linear=stop?0:((fwd?1:0)-(back?1:0))*speedRef.current;
    // A=左(+)、D=右(-)。前轮转角只跟按键有关：
    // 不按 W/S 也照样打方向，倒车时也不会反向。
    const dir=(left?1:0)-(right?1:0);
    const steer=stop?0:dir*MAX_STEER_DEG*Math.PI/180;
    const angular=stop?0:dir*turnRef.current;
    setApplied(p=>p.linear===linear&&p.angular===angular&&p.steer===steer?p:{linear,angular,steer});
    api('/physical',{action:'drive',car:carId,linear,angular,steer}).catch((e:Error)=>{notify(e.message,true);release()});
   }else{
    const go=(k.has('w')||k.has('arrowup'))?1:((k.has('s')||k.has('arrowdown'))?-1:0);
    const stopNow=k.has(' ');
    // 挡位决定方向：前进挡 W 前进/S 倒车；倒挡时反过来（Q 键切换）
    // 挡位只影响“往前还是往后”，这里由 reverse 表达
    const throttle=stopNow?0:(go===0?0:.55);
    const reverse=gearRef.current===-1;
    api('/command',{action:'manual',throttle,brake:stopNow?1:0,
      steer:(k.has('a')||k.has('arrowleft')?-.45:0)+((k.has('d')||k.has('arrowright'))?.45:0),
      actor:carlaActorByCar[carId]||'ego',reverse}).catch((e:Error)=>{notify(e.message,true);release()});
   }
  };
  timer.current=setInterval(tick,taken==='physical'?100:90);
  return()=>{window.removeEventListener('keydown',down);window.removeEventListener('keyup',up);window.removeEventListener('blur',blur);window.removeEventListener('focusin',focus);
    if(timer.current)clearInterval(timer.current);keys.current.clear();
    if(taken==='physical')api('/physical',{action:'exit',car:carId,linear:0,angular:0,steer:0}).catch(()=>{});
    else api('/command',{action:'manual',release:true,throttle:0,brake:1,steer:0}).catch(()=>{})};
 },[captured,taken,carId]);

 const virtualActor=carlaActorByCar[carId]||'ego';
 const cameraTab=tab!=='lidar';
 useEffect(()=>{
  if(!cameraEnabled||kind!=='virtual'||state.source!=='live'||!cameraTab)return;
  let cancelled=false, requested=false;
  virtualCameraRequest=virtualCameraRequest.then(async()=>{
   if(cancelled)return;
   requested=true;
   try{await api('/command',{action:'camera',enabled:true,view,actor:virtualActor})}
   catch(error){if(!cancelled){setCameraEnabled(false);notify((error as Error).message,true)}}
  });
  return ()=>{
   cancelled=true;
   virtualCameraRequest=virtualCameraRequest.then(async()=>{
    if(requested)await api('/command',{action:'camera',enabled:false}).catch(()=>{});
   });
  };
 },[cameraEnabled,kind,state.source,cameraTab,view,virtualActor]);

 async function capture(){
  if(captured){release();return}
  if(kind==='physical'){
   if(state.config.mode==='virtual'){notify('请先切换到「只控制物理车」或「虚实同步控制」模式，再接管物理车',true);return}
   const label=physicalVehicle?.label||carId;
   const item=physicalVehicle;
   if(!item||!item.online){notify(label+' 当前不在线，无法接管',true);return}
   try{await api('/physical',{action:'enter',car:carId,linear:0,angular:0});setTaken('physical');setCaptured(true);notify('已接管 '+label+' 键盘控制')}
   catch(e){notify((e as Error).message,true)}
   return;
  }
  if(state.source!=='live'){notify('手动驾驶需要连接实时 CARLA',true);return}
  if(['running','resetting','stopping'].includes(state.status)){notify('请先停止自动实验，再进入手动驾驶',true);return}
  try{await api('/command',{action:'manual',throttle:0,brake:1,steer:0});setTaken('virtual');setCaptured(true)}catch(e){notify((e as Error).message,true)}
 }

 const carLabel=kind==='physical'?(physicalVehicle?.label??carId):carId;

 const cameraActions=cameraTab&&<>
  {kind==='virtual'&&state.source==='live'&&<select aria-label="相机视角" value={view} onChange={e=>setView(e.target.value)}><option value="follow">跟随相机</option><option value="top">俯视相机</option><option value="front">车载前视</option></select>}
  <button aria-pressed={cameraEnabled} style={{whiteSpace:'nowrap'}} onKeyDown={e=>{if(e.key===' ')e.stopPropagation()}} onClick={()=>setCameraEnabled(value=>!value)}>{cameraEnabled?<VideoOff size={15}/>:<Video size={15}/>} {cameraEnabled?'关闭摄像头':'开启摄像头'}</button>
 </>;
 return <div className="page-fill"><div className="page-title"><div><h1>远程驾驶</h1><span>单一控制来源 · 明确输入焦点</span></div><div className="page-title-actions"><Pill tone={captured?'green':'neutral'}>{captured?(taken==='physical'?'已接管 '+carLabel:'键盘已接管'):'观察模式'}</Pill></div></div>
 <div className="monitor-toolbar"><Tabs items={[{id:'cockpit',label:'驾驶舱'},{id:'sensors',label:'多传感器'},{id:'lidar',label:'点云与投影'}]} value={tab} onChange={value=>{setTab(value);if(value==='lidar')setCameraEnabled(false)}}/><span className="subtle">{state.source==='live'?'CARLA原生传感器':'正在查看历史原始录像'}</span></div>
 <div className="driving-grid"><Panel className="driving-main" title={cameraTab?'主视图':'传感器扩展'} icon={<CameraIcon size={17}/>} action={cameraActions}>
 {!cameraTab?<Empty title="选择原生传感器示例">点云和融合视图由示例中心的 Open3D / LiDAR 投影程序提供；依赖与版本通过检查后在本机窗口运行。</Empty>:cameraEnabled?<Camera state={state} large car={carId} source={kind==='physical'?'car':'carla'}/>:<div className="camera-view"><div className="camera-unavailable"><VideoOff size={26}/><span>摄像头已关闭</span></div></div>}
 <div className="camera-controls"><Video size={16}/><span>{tab==='sensors'?'当前已接入RGB；更多传感器通过示例中心启动':'RGB画面与遥测分别按帧号标记'}</span><span className="subtle">{state.source==='recorded'?'保留原录像配色':'受后端输入超时保护'}</span></div></Panel><div className="driving-side"><Panel title="驾驶控制" icon={<Keyboard size={17}/>}><div className="driving-control-body"><label>受控车辆<select aria-label="受控车辆" value={kind+':'+carId} disabled={captured}
  onChange={e=>{const [k,id]=e.target.value.split(':');setCameraEnabled(false);setKind(k as 'virtual'|'physical');setCarId(id)}}>
  <optgroup label="CARLA 虚拟车">{virtualVehicles.map(({carId:id})=><option key={'v'+id} value={'virtual:'+id}>{id}（虚拟）</option>)}</optgroup>
  <optgroup label="物理车">{fleet.length?fleet.map(({id,label,online})=>
    <option key={'p'+id} value={'physical:'+id}>{label}（物理）{!online?'（离线）':''}</option>):<option value="physical:" disabled>暂无物理车</option>}</optgroup>
</select></label>{kind==='physical'&&<label>线速度<div className="speed-field"><input aria-label="期望线速度" type="number" min={0} max={SPEED_LIMIT} step={0.05} value={speed} disabled={captured} onChange={e=>setSpeed(Math.min(SPEED_LIMIT,Math.max(0,Number(e.target.value)||0)))}/><span>m/s</span></div></label>}
 {kind==='physical'&&<label>角速度<div className="speed-field"><input aria-label="期望角速度" type="number" min={0} max={5} step={0.1} value={turnRate} disabled={captured} onChange={e=>setTurnRate(Math.min(5,Math.max(0,Number(e.target.value)||0)))}/><span>rad/s</span></div></label>}<button className={(captured?'danger':'primary')+' full'} onClick={capture}><MousePointer2 size={16}/>{captured?'结束键盘控制':'进入键盘控制'}</button><div className="key-grid"><span/><kbd>W</kbd><span/><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd></div><div className="key-descriptions">{kind==='physical'?<><span>W/S · 前进 / 后退</span><span>A/D · 左转 / 右转</span><span>Q · 前进/倒挡切换（当前：{gear===1?'前进':'倒挡'}）</span><span>Space · 停车</span><span>Esc · 结束控制</span></>:<><span>W/S · 油门/制动</span><span>A/D · 转向</span><span>Q · 前进/倒挡（当前：{gear===1?'前进':'倒挡'}）</span><span>Space · 制动</span><span>Esc · 释放</span></>}</div><div className="callout"><AlertCircle size={17}/><span>{kind==='physical'?'松开按键即停车；指令中断 1 秒自动刹停。':'失焦或输入超时自动制动，Esc 释放。'}</span></div></div></Panel><Panel title="执行控制量" icon={<Navigation size={17}/>}>{kind==='physical'?<div className="pedals">{[['线速度',applied.linear,'m/s',C.reference,SPEED_LIMIT],['角速度',applied.angular,'rad/s',C.physical,5],['前轮转角',applied.steer*180/Math.PI,'°',C.virtual,MAX_STEER_DEG]].map(([name,value,unit,color,max])=><div key={String(name)}><div><span>{name}</span><strong>{Number(value).toFixed(2)}<small className="unit"> {String(unit)}</small></strong></div><div className="bar"><i style={{width:`${Math.min(100,Math.abs(Number(value))/Number(max)*100)}%`,background:String(color)}}/></div></div>)}</div>:<div className="pedals">{[['油门',state.snapshot.control?.throttle||0,C.reference],['制动',state.snapshot.control?.brake||0,C.obstacle],['转向',state.snapshot.control?.steer||0,C.physical]].map(([name,value,color])=><div key={String(name)}><div><span>{name}</span><strong>{format(value as number,2)}</strong></div><div className="bar"><i style={{width:`${Math.abs(Number(value))*100}%`,background:String(color)}}/></div></div>)}</div>}</Panel></div></div></div>;
}
