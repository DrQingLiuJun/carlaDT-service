import {useEffect,useState} from 'react';
import {CarFront,Check,Cpu,Network,RefreshCw,Route,SlidersHorizontal} from 'lucide-react';
import {Bootstrap,State,AlgoParam,AlgorithmState,Config,Parameter} from './types';
import {carName,Pill} from './components';
import {api} from './api';
import './algorithm-settings.css';

const icons:{[key:string]:typeof Route}={car:CarFront,route:Route,network:Network,cpu:Cpu};
const groups:Record<string,string>={backstepping:'反步增益',limits:'运动学与限幅',feedforward:'前馈',smoothing:'滤波',motor:'电机补偿',driver:'驱动',tracking:'末端跟踪',safety:'保护',speed_estimator:'速度估计',speed_loop:'速度环',lateral_loop:'横向环'};
const SIM_GROUPS:Record<string,string>={session:'运行与速度',safety:'安全间距',reset:'导航归位'};
// 虚拟车运行在 15.5 倍缩放的 CARLA 地图中；带「实物」标记的参数已经是实物小车量纲。
const VIRTUAL_CATEGORIES=new Set(['model','planning','local','virtual_control']);
const MAP_SCALED_UNITS=new Set(['m','m/s','m/s²']);
type Effective={algorithm:string;values:Record<string,number>;fields?:AlgoParam[];geometry?:Record<string,number>;method?:string;version?:number;error?:string};
type Runtime={virtual:Record<string,Record<string,Effective>>;physical:Record<string,Effective>;checked_at:number|null};
type Draft={algorithm:string;values:Record<string,string>};
type UnitInfo={unit:string;factor:number};
const empty:Runtime={virtual:{},physical:{},checked_at:null};

function showNumber(value:number|undefined|null):string{
 if(value==null||!Number.isFinite(value))return '';
 const magnitude=Math.abs(value);
 const digits=magnitude>=1000?0:magnitude>=100?1:magnitude>=10?2:magnitude>=1?3:4;
 return String(magnitude===0?0:Number(value.toPrecision(digits+1)));
}
function finite(value:unknown):number|undefined{return typeof value==='number'&&Number.isFinite(value)?value:undefined}
// factor 把原始值换算成界面显示的实物量纲；提交时再除回去。
function unitInfo(category:string,unit:string|undefined,scale:number):UnitInfo{
 const raw=unit??'';
 const physical=raw.includes('实物');
 const clean=raw.replace('（实物）','').trim();
 const factor=VIRTUAL_CATEGORIES.has(category)&&!physical&&MAP_SCALED_UNITS.has(clean)?1/scale:1;
 return {unit:clean,factor};
}
function simInfo(p:Parameter,scale:number):UnitInfo{
 if(p.key==='speed_kmh'||p.key==='return_speed_kmh')return {unit:'m/s',factor:1/(3.6*scale)};
 if(p.key==='min_gap'||p.key==='arrival_distance')return {unit:'m',factor:1/scale};
 return {unit:p.unit,factor:1};
}

export default function Algorithms({boot,state,reload,notify}:{boot:Bootstrap;state:State;reload:()=>Promise<void>;notify:(message:string,error?:boolean)=>void}){
 const scale=Math.abs(boot.coords?.x_scale??15.5);
 const cars=[...new Set([...boot.actors.map(actor=>carName(actor.id)),...(state.fleet?.vehicles??[]).map(vehicle=>vehicle.id)])].sort((a,b)=>a.localeCompare(b,undefined,{numeric:true}));
 const categories=boot.algorithms?.categories??[];
 const [selected,setSelected]=useState(cars[0]??'Rcar1'),[category,setCategory]=useState('model'),[drafts,setDrafts]=useState<Record<string,Draft>>({});
 const [runtime,setRuntime]=useState<Runtime>(empty),[loading,setLoading]=useState(false),[saving,setSaving]=useState(false);
 const [query,setQuery]=useState('');
 const [sim,setSim]=useState<Record<string,string>>({});
 const running=['running','preparing','manual','resetting','stopping'].includes(state.status);
 const car=cars.includes(selected)?selected:cars[0];
 const configuration=(state.config as Config&{algorithms?:{vehicles?:Record<string,AlgorithmState>}}).algorithms?.vehicles?.[car];
 const current=category==='control'?runtime.physical[car]:runtime.virtual[car]?.[category];
 const tab=categories.find(entry=>entry.id===category);
 const saved=configuration?.selection?.[category];
 const baseline=saved??(current?.error?undefined:current?.algorithm)??(category==='local'&&car!=='Rcar1'?'local_off':category==='control'?'':tab?.algorithms[0]?.id)??'';
 const key=`${car}:${category}`;
 const draft=drafts[key]??{algorithm:baseline,values:{}};
 const algorithm=tab?.algorithms.find(entry=>entry.id===draft.algorithm);
 const fields:AlgoParam[]=category==='control'?(current?.algorithm===draft.algorithm?current?.fields??[]:[]):algorithm?.params??[];
 const committed=configuration?.values?.[draft.algorithm]??{};

 function actualRaw(p:AlgoParam){return current?.algorithm===draft.algorithm?finite(current?.values?.[p.key]):undefined}
 function fieldView(p:AlgoParam){
  const {unit,factor}=unitInfo(category,p.unit,scale);
  // 默认显示实际生效值：运行态回读优先，其次已保存配置，最后算法默认值。
  const effectiveRaw=actualRaw(p)??finite(committed[p.key])??finite(p.default);
  const effectiveDisplay=effectiveRaw===undefined?undefined:effectiveRaw*factor;
  const baselineText=showNumber(effectiveDisplay);
  const draftValue=draft.values[p.key];
  const value=draftValue!==undefined?draftValue:baselineText;
  const pending=draftValue!==undefined&&(draftValue.trim()===''||(baselineText!==''?Number(draftValue)!==Number(baselineText):Number.isFinite(Number(draftValue))));
  const min=finite(p.min),max=finite(p.max);
  return {unit,factor,baselineText,value,pending,min:min===undefined?undefined:Number((min*factor).toPrecision(7)),max:max===undefined?undefined:Number((max*factor).toPrecision(7))};
 }
 function simView(p:Parameter){
  const {unit,factor}=simInfo(p,scale);
  const raw=finite((state.config as unknown as Record<string,unknown>)[p.key]);
  const baselineText=showNumber(raw===undefined?undefined:raw*factor);
  const draftValue=sim[p.key];
  const value=draftValue!==undefined?draftValue:baselineText;
  const pending=draftValue!==undefined&&(draftValue.trim()===''||(baselineText!==''?Number(draftValue)!==Number(baselineText):Number.isFinite(Number(draftValue))));
  const min=finite(p.min),max=finite(p.max);
  return {unit,factor,baselineText,value,pending,min:min===undefined?undefined:Number((min*factor).toPrecision(7)),max:max===undefined?undefined:Number((max*factor).toPrecision(7))};
 }

 const text=query.trim().toLowerCase();
 const fieldViews=fields.filter(p=>`${p.label} ${p.key} ${groups[p.group]??p.group}`.toLowerCase().includes(text)).map(p=>({p,v:fieldView(p)}));
 const pendingFields=fields.filter(p=>fieldView(p).pending);
 const simViews=boot.parameters.map(p=>({p,v:simView(p)}));
 const simDirty=simViews.some(entry=>entry.v.pending);
 const dirty=category==='simulation'?simDirty:draft.algorithm!==baseline||pendingFields.length>0;

 useEffect(()=>{
  let stale=false;
  api<Runtime>('/algorithms/runtime').then(result=>{if(!stale)setRuntime(result)}).catch(()=>{});
  return()=>{stale=true};
 },[state.status,state.revision]);

 async function refresh(){
  setLoading(true);
  try{setRuntime(await api<Runtime>('/algorithms/runtime?refresh=true'))}
  catch(error){notify((error as Error).message,true)}
  finally{setLoading(false)}
 }
 useEffect(()=>{void refresh()},[]);

 function changeCategory(next:string){setCategory(next);setQuery('')}
 function setValue(field:string,value:string){setDrafts(all=>({...all,[key]:{...draft,values:{...draft.values,[field]:value}}}))}
 async function apply(scope:'current'|'all',launchFormation=false){
  setSaving(true);
  try{
   const values=Object.fromEntries(pendingFields.map(p=>{
    const entered=draft.values[p.key];
    if(entered===undefined||!entered.trim()||!Number.isFinite(Number(entered)))throw new Error(p.label+' 需要有效数值');
    const {factor}=unitInfo(category,p.unit,scale);
    return [p.key,Number(entered)/factor];
   }));
   const result=await api<{cars:string[]}>('/algorithms/apply',{scope,car,category,algorithm:draft.algorithm,values:scope==='all'?{...committed,...values}:values});
   if(launchFormation){
    const deployed=await api<{result:{written:boolean;started:boolean;detail:string}}>('/algorithms/apply',{category:'formation'});
    if(!deployed.result.written||!deployed.result.started)throw new Error(deployed.result.detail||'编队节点未确认启动');
   }
   await reload();
   setDrafts(all=>{const next={...all};for(const applied of result.cars)delete next[`${applied}:${category}`];return next});
   notify(launchFormation?'编队节点已启动':`已应用于 ${result.cars.join('、')}，将在下次启动时核对生效值`);
  }catch(error){notify((error as Error).message,true)}
  finally{setSaving(false)}
 }
 async function applySimulation(){
  setSaving(true);
  try{
   const changed=simViews.filter(entry=>entry.v.pending);
   if(!changed.length)return;
   const payload=Object.fromEntries(changed.map(({p,v})=>{
    const entered=sim[p.key];
    if(entered===undefined||!entered.trim()||!Number.isFinite(Number(entered)))throw new Error(p.label+' 需要有效数值');
    return [p.key,Number(entered)/v.factor];
   }));
   await api('/config',payload);await reload();setSim({});notify('全局仿真参数已保存');
  }catch(error){notify((error as Error).message,true)}finally{setSaving(false)}
 }

 const geometryScale=VIRTUAL_CATEGORIES.has(category)?scale:1;
 return <div className="page-fill algorithm-settings">
  <div className="page-title"><h1>算法配置</h1><div className="page-title-actions">
   <button onClick={refresh} disabled={loading} title="回读车端参数"><RefreshCw size={15}/>{loading?'正在回读':'回读参数'}</button>
   {category==='simulation'?<button className="primary" disabled={running||saving||!simDirty} onClick={applySimulation}><Check size={15}/>应用全局参数</button>:category==='formation'?<>
    <button disabled={running||saving||car!=='Rcar1'||!dirty} onClick={()=>apply('current')}>应用于当前</button>
    <button className="primary" disabled={running||saving||car!=='Rcar1'} onClick={()=>apply('current',true)}>启动编队节点</button>
   </>:<>
    <button disabled={running||saving||!draft.algorithm} onClick={()=>apply('all')}>应用于全部</button>
    <button className="primary" disabled={running||saving||!draft.algorithm||!dirty} onClick={()=>apply('current')}><Check size={15}/>应用于当前</button>
   </>}
  </div></div>
  <div className="algorithm-workspace">
   <aside className="algorithm-navigation">
    <label title={category==='simulation'?'全局参数对所有车辆同时生效':undefined}>车辆<select aria-label="车辆" disabled={category==='simulation'} value={category==='simulation'?'':car??''} onChange={e=>setSelected(e.target.value)}>{category==='simulation'&&<option value="">全部车辆</option>}{cars.map(name=><option key={name}>{name}</option>)}</select></label>
    <div role="tablist" aria-label="算法大类">
    {categories.map(item=>{const Icon=icons[item.icon]??Route;return <button key={item.id} role="tab" aria-selected={category===item.id} onClick={()=>changeCategory(item.id)}><Icon size={17}/>{item.label}</button>})}
    <button role="tab" aria-selected={category==='simulation'} onClick={()=>changeCategory('simulation')}><SlidersHorizontal size={17}/>全局仿真参数</button>
    </div>
   </aside>
   <section className="algorithm-panel">
    <header><h2>{tab?.label??'全局仿真参数'}</h2>
     {category==='simulation'
      ?<Pill tone={simDirty?'orange':'green'}>{simDirty?'待保存':'已保存'}</Pill>
      :<><label className="algorithm-choice">算法<select aria-label="算法" value={draft.algorithm} onChange={e=>{setDrafts(all=>({...all,[key]:{algorithm:e.target.value,values:{}}}))}}>
        {!draft.algorithm&&<option value="">等待车端确认</option>}
        {tab?.algorithms.map(item=><option key={item.id} value={item.id}>{item.label}</option>)}
       </select></label><Pill tone={dirty?'orange':current&&!current.error?'green':'blue'}>{dirty?'待保存':current?.error?'车端未确认':current?'已回读':Object.keys(committed).length?'配置值':'目录默认值'}</Pill></>}
    </header>
    {category!=='simulation'&&<div className="algorithm-metadata">
     <label>查找参数<input type="search" placeholder="名称或字段" value={query} onChange={e=>setQuery(e.target.value)}/></label>
     {current?.method&&<code>{current.method}</code>}
     {current?.geometry&&<span>实物车身 {(current.geometry.length/geometryScale).toFixed(3)} × {(current.geometry.width/geometryScale).toFixed(3)} m</span>}
     {current?.version!=null&&<span>车端配置 v{current.version}</span>}
     {runtime.checked_at&&<time>{new Date(runtime.checked_at*1000).toLocaleTimeString('zh-CN',{timeZone:'Asia/Shanghai'})}</time>}
    </div>}
    <div className="algorithm-param-scroll" tabIndex={0} aria-label="参数列表">
     <div className="algorithm-param-grid">
      {category==='simulation'
       ?simViews.map(({p,v})=><label className="algorithm-param-card" key={p.key}>
         <span className="algorithm-param-meta">
          <span className="algorithm-param-title"><strong>{p.label}</strong>{v.pending&&<em className="algorithm-pending" title={'当前生效值：'+(v.baselineText||'未确认')}>待保存</em>}</span>
          <small>{SIM_GROUPS[p.group]??p.group} · {p.key}</small>
         </span>
         <span className="algorithm-unit">
          <input aria-label={p.label} type="number" step="any" min={v.min} max={v.max} value={v.value} placeholder={v.baselineText?'':'自动'} onChange={e=>setSim({...sim,[p.key]:e.target.value})}/>
          <span>{v.unit}</span>
         </span>
        </label>)
       :fieldViews.map(({p,v})=><label className="algorithm-param-card" key={p.key} title={p.help||undefined}>
         <span className="algorithm-param-meta">
          <span className="algorithm-param-title"><strong>{p.label}</strong>{v.pending&&<em className="algorithm-pending" title={'当前生效值：'+(v.baselineText||'未确认')}>待保存</em>}</span>
          <small>{groups[p.group]??p.group} · {p.key}</small>
         </span>
         <span className="algorithm-unit">
          <input aria-label={p.label} type="number" step="any" min={v.min} max={v.max} value={v.value} placeholder={v.baselineText?'':'自动'} onChange={e=>setValue(p.key,e.target.value)}/>
          <span>{v.unit}</span>
         </span>
        </label>)}
     </div>
     {category!=='simulation'&&!fieldViews.length&&<p className="algorithm-empty">{query?'没有匹配的参数':current?.error??(category==='control'?'等待对应控制器回读参数':'此算法没有可调参数')}</p>}
    </div>
    <footer><span>{category==='simulation'?boot.parameters.length:fieldViews.length} 项参数</span>
     {category!=='simulation'&&fieldViews.some(({v})=>v.baselineText==='')&&<span className="algorithm-scroll-hint">“自动”由地图与车身几何实时推导</span>}
     {simDirty||pendingFields.length>0?<span className="algorithm-pending">待保存 {category==='simulation'?simViews.filter(e=>e.v.pending).length:pendingFields.length}</span>:null}
    </footer>
   </section>
  </div>
 </div>;
}