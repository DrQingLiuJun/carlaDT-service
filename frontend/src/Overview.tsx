import {useEffect,useRef,useState} from 'react';
import {Plug,Activity,ArrowUpRight,Video,Waypoints,GitCompareArrows} from 'lucide-react';
import {Bootstrap,State,Trace,Page} from './types';
import {Panel,Pill,C,carName} from './components';
import {MapView} from './MapView';
import {CarCamera} from './CarCamera';
import {FleetCards, ServerResources} from './FleetCards';
import {api} from './api';
import './fleet-cards.css';

export function Camera({state,large=false,car='Rcar1',source}:{state:State;large?:boolean;car?:string;source?:'carla'|'car'}){
 const remote=source?source==='car':state.config.mode==='physical';
 const video=useRef<HTMLVideoElement>(null);const lastSeek=useRef(0);
 useEffect(()=>{const el=video.current;if(!el)return;if(Math.abs(el.currentTime-state.cursor)>.5&&Date.now()-lastSeek.current>300){el.currentTime=state.cursor;lastSeek.current=Date.now()}if(state.status==='running'&&state.source==='recorded'){el.playbackRate=state.rate;el.play().catch(()=>{})}else el.pause()},[state.cursor,state.status,state.rate,state.source]);
 if(state.source==='live'&&remote)return <CarCamera key={car} car={car} large={large}/>;
 return <div className={'camera-view '+(large?'large-camera':'')}>
   {state.source==='live'?(state.snapshot.camera?<img src="/api/camera" alt="CARLA实时相机"/>:<div className="camera-unavailable"><Video size={30}/><span>相机未启用</span><span>进入远程驾驶页面开启相机</span></div>):<video ref={video} key={state.snapshot.run} src={`/api/video?camera=true&run=${state.snapshot.run}`} muted playsInline preload="auto" onLoadedMetadata={()=>{if(video.current)video.current.currentTime=state.cursor}}/>}
   <div className="camera-tag"><span className={state.source==='live'?'live-dot':'record-dot'}/>{state.source==='live'?'CARLA 实时相机':'历史实验录像'}</div>
   <div className="camera-corner">{state.source==='live'?'RGB':state.snapshot.run?.replace('p4_','').replace('_final','').toUpperCase()}</div>
 </div>
}

export function Timeline({t,summary,compact=false,windows}:{t:number;summary?:any;compact?:boolean;windows?:any}){
 const events=summary?.reference_anchor_events||[];const recorded=[{id:'cross',name:'路口通行',blocked:summary?.measured_occupancy_s?.obstacle1_envelope||[],win:summary?.console_reference_window||[0,0],v:summary?.measured_occupancy_s?.virtual_body?.[0]?.[1],p:summary?.measured_occupancy_s?.physical_body?.[0]?.[1],label:'完整驶离'},...['borrow_start','return_start'].map((id,i)=>({id,name:i?'回归车道':'借道开始',win:events.find((x:any)=>x.event===id)?.window||[0,0],v:events.find((x:any)=>x.event===id&&x.actor==='virtual')?.time_s,p:events.find((x:any)=>x.event===id&&x.actor==='physical')?.time_s,label:'参考进度锚点'}))];const data=windows?[{id:'cross',name:'路口驶离',blocked:windows.protected||[],win:[windows.cross_start,windows.cross_deadline],v:null,p:null,label:'合同允许区间'},...(windows.events||[]).map((e:any)=>({id:e.name,name:e.name==='borrow_start'?'借道开始':'回归车道',win:e.window,v:null,p:null,label:'参考锚点'}))]:recorded;
 return <div className={'timeline '+(compact?'compact-timeline':'')}><div className="timeline-ticks"><span/><div>{[0,4,8,12,16,20,24].map(x=><span key={x} style={{left:`${x/24*100}%`}}>{x} s</span>)}</div><span/></div>{data.map(e=><div className="timeline-row" key={e.id}><span>{e.name}</span><div className="time-track">{((e as any).blocked||[]).map((b:number[],i:number)=><div key={i} className="blocked-interval" title={windows?'预测车辆包络占用':'实测车辆包络占用'} style={{left:`${Math.max(0,b[0])/24*100}%`,width:`${Math.max(0,Math.min(24,b[1])-Math.max(0,b[0]))/24*100}%`}}/>)}<div className="window-interval" style={{left:`${e.win[0]/24*100}%`,width:`${(e.win[1]-e.win[0])/24*100}%`}}/><div className="time-now" style={{left:`${t/24*100}%`}}/>{e.v!=null&&<i className="time-dot virtual" style={{left:`${e.v/24*100}%`}}/>}{e.p!=null&&<i className="time-dot physical" style={{left:`${e.p/24*100}%`}}/>}</div><span className="time-window-label">{e.win[0].toFixed(2)}–{e.win[1].toFixed(2)} s</span></div>)}{!compact&&<div className="timeline-note"><i className="window-key"/>参考允许区间<span><i className="dot-key" style={{background:C.obstacle}}/>{windows?'预测占用':'实测占用'}</span><span><i className="dot-key" style={{background:C.virtual}}/>QV</span><span><i className="dot-key" style={{background:C.physical}}/>QP</span><span>路口为完整驶离；借道/回归为进度锚点</span></div>}</div>
}

export default function Overview({boot,state,traces,summary,navigate}:{boot:Bootstrap;state:State;traces:Trace[];summary:any;navigate:(p:Page)=>void}){
 const [connecting,setConnecting]=useState(false);
 const [feedback,setFeedback]=useState('');
 async function connectFleet(){
  setConnecting(true);
  setFeedback('');
  try{setFeedback((await api('/fleet/connect',{})).message)}
  catch(e){setFeedback(e instanceof Error?e.message:'连接失败')}
  finally{setConnecting(false)}
 }
 const s=state.snapshot;
 // 服务器资源每 3 秒单独拉一次，不依赖快照推送节奏
 const [res,setRes]=useState(state.resources);
 useEffect(()=>{let alive=true;
  const pull=()=>{api<{current:State['resources']}>('/resources').then(d=>{if(alive&&d&&d.current)setRes(d.current)}).catch(()=>{})};
  const timer=setInterval(pull,3000);
  return()=>{alive=false;clearInterval(timer)}} ,[]); // eslint-disable-line
 const r=res||state.resources;
 const decision=s.traffic_decision,decisionLabel=decision?({cruise:'车道巡航',accelerate:'加速通过',crossing:'正在通过',yield:'减速让行',waiting:'停车等待',blocked:'冲突区占用'}[decision.state]||'车道巡航'):'';
 const fleet=s.physical_fleet??state.fleet?.vehicles??[];const onlineCount=fleet.filter(v=>v.online).length;
 return <div className="overview-page page-fill">
  {feedback&&<button type="button" role="status" onClick={()=>setFeedback('')} style={{position:'fixed',right:24,top:76,zIndex:1000,maxWidth:460,padding:'12px 16px',borderRadius:10,background:'#163456',color:'white',border:0,cursor:'pointer'}}>{feedback}　×</button>}
  <div className="overview-body fleet-dashboard">
   <div className="overview-main"><Panel className="map-panel" title="实时地图平面图" icon={<Waypoints size={17}/>} action={<>{decision&&<Pill tone={['yield','waiting','blocked'].includes(decision.state)?'orange':'green'}>Rcar1 · {decisionLabel}{decision.waiting_for?' · '+carName(decision.waiting_for):''}</Pill>}<span className="subtle">动捕坐标 · XY</span></>}><MapView map={boot.map} planningMap={boot.planning_map} snapshot={s} traces={traces} actors={boot.actors} coords={boot.coords} mode={state.config.mode}/></Panel></div>
   <div className="fleet-dashboard-side">
    <Panel className="fleet-status-panel" title="车辆状态" icon={<GitCompareArrows size={20}/>} action={<><Pill tone={onlineCount ? 'green' : undefined}>{onlineCount}/{fleet.length} 在线</Pill><button type="button" className="text-button" disabled={connecting} onClick={connectFleet} title="检查在线车辆，恢复缺失的电量和动捕服务"><Plug size={16}/>{connecting?'连接中…':'连接'}</button></>}><FleetCards vehicles={fleet}/></Panel>
    <Panel className="fleet-host-panel" title="服务器资源" icon={<Activity size={18}/>}
      action={<button className="text-button" onClick={()=>navigate('resources')} title="打开服务器资源详情">
        d223 <ArrowUpRight size={15} aria-hidden="true"/>
      </button>}>
      <ServerResources resources={r}/>
    </Panel>
   </div>
  </div>
 </div>
}
