import {useState} from 'react';
import {Download,Pause,Play,GitCompareArrows,Maximize2,Waypoints,Clock3} from 'lucide-react';
import {Bootstrap,State,Trace} from './types';
import {Panel,Tabs,Pill,DataChart,C,Empty} from './components';
import {MapView} from './MapView';
import {Timeline} from './Overview';
import {mapCoordinates} from './mapCoordinates';
import {format} from './api';

export default function Monitor({boot,state,traces,summary}:{boot:Bootstrap;state:State;traces:Trace[];summary:any}){
 const [tab,setTab]=useState('trajectory'),[freeze,setFreeze]=useState<State['snapshot']|null>(null),[range,setRange]=useState('all');const snap=freeze??state.snapshot;const t=snap.t;
 const liveRows=(state as any).liveTraces as Trace[]|undefined;const full=state.source==='live'?(liveRows||[]):traces;
 const co=boot.coords,scale=Math.abs(co?.x_scale??15.5),ySign=co?.y_sign??-1;
 const {toX,toY}=mapCoordinates(co);
 const mapX=(value:number|undefined|null)=>typeof value==='number'&&Number.isFinite(value)?toX(value):value;
 const mapY=(value:number|undefined|null)=>typeof value==='number'&&Number.isFinite(value)?toY(value):value;
 // 实时快照是 CARLA 地图量纲，归档记录（run_records）已经存成动捕坐标 + 实物 m/s、rad。
 const live=state.source==='live';
 const num=(value:any)=>typeof value==='number'&&Number.isFinite(value)?value as number:null;
 const length=(value:any)=>{const v=num(value);return v==null?null:(live?v/scale:v)};
 const angle=(value:any)=>{const v=num(value);return v==null?null:(live?v*ySign*180/Math.PI:v*180/Math.PI)};
 // 界面统一用实物小车量纲 + 动捕坐标系：位置转成动捕坐标，速度转成实物 m/s，航向按动捕坐标轴取向。
 const data=full.filter(p=>p.t<=t+.05&&(range==='all'||p.t>=t-Number(range))).map(p=>{
  const vv=length(p.vv),pv=length(p.pv);
  return {...p,
   vx:live?mapX(num(p.vx)):num(p.vx),vy:live?mapY(num(p.vy)):num(p.vy),
   px:live?mapX(num(p.px)):num(p.px),py:live?mapY(num(p.py)):num(p.py),
   rx:live?mapX(num(p.rx)):num(p.rx),ry:live?mapY(num(p.ry)):num(p.ry),
   vv,pv,dv:vv!=null&&pv!=null?pv-vv:null,
   heading_v:angle(p.heading_v),heading_p:angle(p.heading_p),
   eh:angle(p.eh),es:length(p.es),ed:length(p.ed),error:length(p.error),gap:length(p.gap)};
 });
 const both=(a:string,b:string)=>[{key:a,name:'CARLA 虚拟车',color:C.virtual},{key:b,name:'ROS 物理车',color:C.physical,dash:true}];
 const charts=tab==='state'?[['行驶速度','m/s',both('vv','pv')],['X 动捕坐标','m',both('vx','px')],['Y 动捕坐标','m',both('vy','py')],['航向角','°',both('heading_v','heading_p')]]:tab==='control'?[['CARLA 油门','0–1',[{key:'throttle',name:'油门',color:C.virtual}]],['CARLA 制动','0–1',[{key:'brake',name:'制动',color:C.obstacle}]],['CARLA 归一化转向','−1–1',[{key:'steer',name:'转向',color:C.virtual}]]]:[['纵向位置误差','m',[{key:'es',name:'sP − sV',color:C.virtual}]],['横向位置误差','m',[{key:'ed',name:'dP − dV',color:C.physical}]],['航向误差','°',[{key:'eh',name:'ψP − ψV',color:'#b19aff'}]],['速度误差','m/s',[{key:'dv',name:'vP − vV',color:C.reference}]]];
 const errorPosition=snap.error?.position;
 const positionError=typeof errorPosition==='number'&&Number.isFinite(errorPosition)?(live?errorPosition/scale:errorPosition):undefined;
 function exportData(){const blob=new Blob([JSON.stringify({source:state.source,run:state.snapshot.run,data},null,2)],{type:'application/json'});const u=URL.createObjectURL(blob);const a=document.createElement('a');a.href=u;a.download='twin-telemetry.json';a.click();URL.revokeObjectURL(u)}
 return <div className="page-fill"><div className="page-title"><div><h1>虚实监测</h1><span>动捕坐标系 · 实物小车量纲</span></div><div className="page-title-actions"><select aria-label="监测时间范围" value={range} onChange={e=>setRange(e.target.value)}><option value="all">全时间范围</option><option value="10">最近10秒</option><option value="5">最近5秒</option></select><button onClick={()=>setFreeze(freeze===null?state.snapshot:null)}>{freeze===null?<Pause size={15}/>:<Play size={15}/ >}{freeze===null?'冻结显示':'返回实时'}</button><button onClick={exportData}><Download size={15}/>导出数据</button></div></div>
 <div className="monitor-toolbar"><Tabs items={[{id:'trajectory',label:'坐标轨迹'},{id:'state',label:'状态量'},{id:'control',label:'控制量'},{id:'error',label:'误差量'},{id:'windows',label:'动态时间窗'}]} value={tab} onChange={setTab}/><div className="monitor-summary"><span>位置差 <strong>{format(positionError,3)} m</strong></span><span>t <strong>{format(t,2)} s</strong></span><Pill tone="blue">{state.source==='live'?'实时观测':'旧实验归档'}</Pill></div></div>
 {tab==='error'?<Panel title="虚实误差"><Empty title="ROS 物理车尚未接入">接入真实车辆位姿后计算虚实误差；当前不生成模拟物理车数据。</Empty></Panel>:tab==='trajectory'?<div className="monitor-trajectory"><Panel className="map-panel" title="XY 坐标轨迹" icon={<Waypoints size={17}/>} action={<span className="subtle">等比例动捕坐标</span>}><MapView map={boot.map} planningMap={boot.planning_map} snapshot={snap} traces={full} actors={boot.actors} coords={boot.coords} mode={state.config.mode}/></Panel><div className="trajectory-charts">{[['X 动捕坐标','m',both('vx','px')],['Y 动捕坐标','m',both('vy','py')],['航向角','°',both('heading_v','heading_p')]].map(([title,unit,lines])=><Panel key={String(title)} title={String(title)}><DataChart data={data} lines={lines as any} unit={String(unit)}/></Panel>)}</div></div>:tab==='windows'?<div className="windows-layout"><Panel className="map-panel" title="冲突区与空间轨迹" icon={<Waypoints size={17}/>}><MapView map={boot.map} planningMap={boot.planning_map} snapshot={snap} traces={full} coords={boot.coords} mode={state.config.mode}/></Panel><Panel title="已选通行合同" icon={<Clock3 size={17}/>} action={<Pill>参考时刻 ≠ 车身进入时刻</Pill>}><Empty title="当前为 CARLA 路线导航">时间窗将在相应规划模块接入后显示。</Empty></Panel></div>:<div className="chart-grid">{charts.map(([title,unit,lines])=><Panel key={String(title)} title={String(title)} action={<span className="subtle">{String(unit)}</span>}><DataChart data={data} lines={lines as any} unit={String(unit)} zero={tab==='error'}/></Panel>)}</div>}
 </div>
}