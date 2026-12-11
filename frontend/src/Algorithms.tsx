import {useMemo,useState} from 'react';
import {Route,Cpu,Network,GitBranch,RotateCcw,Save,Upload,CheckCircle2,AlertCircle,SlidersHorizontal} from 'lucide-react';
import {Bootstrap,State,AlgorithmCatalog,AlgorithmState,AlgoParam,Config} from './types';
import {Panel,Pill} from './components';
import {api} from './api';

const ICONS:{[k:string]:typeof Route}={route:Route,cpu:Cpu,network:Network};
const SIM='simulation';
const SIM_GROUPS:[string,string][]=[['session','运行与速度'],['safety','安全间距'],['reset','导航归位']];
const GROUP_LABEL:{[k:string]:{[k:string]:string}}={
 planning:{search:'搜索',goal:'终点判定',smooth:'平滑',wide:'转弯'},
 control:{backstepping:'反步增益',limits:'整车限制',speed_loop:'速度环',lateral_loop:'横向环',tracking:'到位判定',safety:'安全保护',
          'pid.longitudinal':'纵向 PID','pid.lateral':'横向 PID','pid.heading':'航向 PID','pid.speed':'速度 PID'},
 formation:{kinematics:'车辆运动学',tracking:'轨迹跟踪',control:'控制限幅',formation:'编队几何',obstacle:'避障与回队'},
};

function clone<T>(v:T):T{return JSON.parse(JSON.stringify(v))}

export default function Algorithms({boot,state,reload,notify}:{boot:Bootstrap;state:State;reload:()=>Promise<void>;notify:(m:string,e?:boolean)=>void}){
 const catalog:AlgorithmCatalog=boot.algorithms||{categories:[]};
 const saved:AlgorithmState=(state.config as any).algorithms||{selection:{},values:{}};
 const [draft,setDraft]=useState<AlgorithmState>(()=>clone(saved));
 const [sim,setSim]=useState<Config>(()=>clone(state.config));
 const [category,setCategory]=useState(catalog.categories[0]?.id||'planning');
 const [saving,setSaving]=useState(false),[applying,setApplying]=useState('');

 const algoChanged=JSON.stringify(draft)!==JSON.stringify(saved);
 const simChanged=JSON.stringify(sim)!==JSON.stringify(state.config);
 const changed=algoChanged||simChanged;

 const cat=catalog.categories.find(c=>c.id===category);
 const activeId=draft.selection?.[category]||'';
 const viewing=cat?.algorithms.find(a=>a.id===activeId)||cat?.algorithms[0];
 const values=(viewing&&draft.values?.[viewing.id])||{};

 function selectAlgorithm(id:string){
  setDraft(d=>({...d,selection:{...d.selection,[cat!.id]:id},values:{...d.values,[id]:d.values?.[id]||{}}}));
 }
 function setParam(id:string,key:string,raw:string,p:AlgoParam){
  let v=Number(raw);if(!Number.isFinite(v))v=p.default;
  if(p.min!=null)v=Math.max(p.min,v);if(p.max!=null)v=Math.min(p.max,v);
  setDraft(d=>({...d,values:{...d.values,[id]:{...(d.values?.[id]||{}),[key]:v}}}));
 }
 function resetOne(id:string){setDraft(d=>({...d,values:{...d.values,[id]:{}}}))}
 function resetAll(){
  const next=clone(saved);for(const c of catalog.categories)for(const a of c.algorithms)next.values[a.id]={};
  setDraft(next);setSim(clone(state.config));
 }

 async function save(){
  setSaving(true);
  try{await api('/config',{...sim,algorithms:draft});await reload();notify('算法配置已保存，下次启动生效')}
  catch(e){notify((e as Error).message,true)}finally{setSaving(false)}
 }
 async function apply(){
  if(!cat)return;
  setApplying(cat.id);
  try{
   if(changed)await save();
   await api<{result:unknown}>('/algorithms/apply',{category:cat.id});
   notify(cat.id==='control'?'控制器已下发到车端并完成服务切换':'编队节点参数已写入车端');
  }catch(e){notify((e as Error).message,true)}finally{setApplying('')}
 }

 const groups=useMemo(()=>{
  const out:{key:string;items:AlgoParam[]}[]=[];
  for(const p of viewing?.params||[]){
   let g=out.find(x=>x.key===p.group);
   if(!g){g={key:p.group,items:[]};out.push(g)}
   g.items.push(p);
  }
  return out;
 },[viewing]);

 return <div className="page-fill">
  <div className="page-title">
   <div><h1>算法配置</h1><span>选择各类别当前启用的算法，并在线调整其生效参数</span></div>
   <div className="page-title-actions">
    <Pill tone={changed?'orange':'green'}>{changed?'有未保存修改':'配置已保存'}</Pill>
    <button onClick={resetAll}><RotateCcw size={16}/>恢复默认</button>
    <button onClick={save} disabled={saving||!changed}><Save size={16}/>{saving?'保存中…':'保存配置'}</button>
    {cat&&cat.id!=='planning'&&<button className="primary" onClick={apply} disabled={!!applying}><Upload size={16}/>{applying?'下发中…':cat.id==='control'?'下发到车端':'启动编队节点'}</button>}
   </div>
  </div>

  <div className="algo-layout" style={category===SIM?{gridTemplateColumns:'210px minmax(0,1fr)'}:undefined}>
   {/* 左：算法大类 */}
   <div className="algo-rail" role="tablist" aria-label="算法大类">
    {catalog.categories.map(c=>{const Icon=ICONS[c.icon]||Route;const on=c.id===category;
     return <button key={c.id} role="tab" aria-selected={on} className={on?'active':''} onClick={()=>setCategory(c.id)}>
      <Icon size={17}/><span>{c.label}</span><em className="count">{c.algorithms.length}</em>
     </button>})}
    <div className="algo-rail-sep"/>
    <button role="tab" aria-selected={category===SIM} className={category===SIM?'active':''} onClick={()=>setCategory(SIM)}>
     <SlidersHorizontal size={17}/><span>全局仿真参数</span>
    </button>
    <div className="algo-rail-note">左侧选择大类，中间选择算法；右侧调整当前算法参数</div>
   </div>

   {category===SIM
    ?<Panel className="algo-main" title="全局仿真参数" icon={<SlidersHorizontal size={17}/>} action={<span className="subtle">作用于 CARLA 导航本身</span>}>
      <div className="algo-params wide">
       {SIM_GROUPS.map(([gid,glabel])=>{const items=boot.parameters.filter(p=>p.group===gid);if(!items.length)return null;
        return <div className="algo-group" key={gid}>
         <h4>{glabel}</h4>
         {items.map(p=><label className="algo-param" key={p.key}>
          <span className="algo-param-label">{p.label}</span>
          <span className="algo-param-input">
           <input aria-label={p.label} type="number" step="0.01" min={p.min} max={p.max}
             value={Number((sim as any)[p.key])}
             onChange={e=>{let v=Number(e.target.value);if(!Number.isFinite(v))v=p.default;
               if(p.min!=null)v=Math.max(p.min,v);if(p.max!=null)v=Math.min(p.max,v);
               setSim({...sim,[p.key]:v} as Config)}}/>
           <em>{p.unit}</em>
          </span>
         </label>)}
        </div>})}
      </div>
     </Panel>
    :<>
     <Panel className="algo-main" title={(cat?.label||'')+' · 算法'} icon={<GitBranch size={17}/>} action={<span className="subtle">{cat?.hint}</span>}>
      <p className="algo-desc">{cat?.desc}</p>
      <div className="algo-cards">
       {cat?.algorithms.map(a=>{const on=a.id===activeId;
        return <button key={a.id} className={'algo-card'+(on?' active':'')} aria-pressed={on} onClick={()=>selectAlgorithm(a.id)}>
         <span className={'algo-radio'+(on?' on':'')} aria-hidden="true">{on&&<CheckCircle2 size={15}/>}</span>
         <span className="algo-card-body">
          <span className="algo-card-head">
           <strong>{a.label}</strong>
           {a.tag&&<em className="algo-tag">{a.tag}</em>}
           {on&&<em className="algo-on">启用中</em>}
          </span>
          <span className="algo-card-desc">{a.desc}</span>
          <span className="algo-card-meta">
           {a.source&&<code>{a.source}</code>}
           {a.service&&<code>{a.service}</code>}
           {a.package&&<code>{a.package} · {a.node}</code>}
           <em>{a.params.length} 项参数</em>
          </span>
         </span>
        </button>})}
      </div>
     </Panel>

     <Panel className="algo-side" title={viewing?viewing.label+' · 参数':'参数'} icon={<Route size={17}/>}
       action={viewing?<button className="text-button" onClick={()=>resetOne(viewing.id)}><RotateCcw size={14}/>全部默认</button>:undefined}>
      {viewing
       ?<div className="algo-params">
         {groups.map(g=><div className="algo-group" key={g.key}>
           <h4>{GROUP_LABEL[cat!.id]?.[g.key]||g.key}</h4>
           {g.items.map(p=>{const v=values[p.key]??p.default;
            return <label className="algo-param" key={p.key} title={p.help||''}>
             <span className="algo-param-label">{p.label}{p.help&&<i className="algo-help" aria-label={p.help}>?</i>}</span>
             <span className="algo-param-input">
              <input aria-label={p.label} type="number" value={v} step={p.step} min={p.min??undefined} max={p.max??undefined}
                onChange={e=>setParam(viewing.id,p.key,e.target.value,p)}/>
              {p.unit&&p.unit!=='开关'&&<em>{p.unit}</em>}
             </span>
            </label>})}
          </div>)}
         <div className="algo-tip"><AlertCircle size={15}/><span>
          {cat!.id==='planning'?'参数在下次启动或重置时生效。':'参数写入车端 YAML 后约 1 秒自动生效，无需重启节点。'}
         </span></div>
        </div>
       :<div className="algo-empty">该类别尚未实现算法</div>}
     </Panel>
    </>}
  </div>
 </div>
}