import {mapCoordinates} from './mapCoordinates';
import {useEffect,useState} from 'react';
import {Check,Plus,RotateCcw,Save,Trash2,Undo2,Scan as VectorSquare} from 'lucide-react';
import {Coords,ObstacleEditor,ObstacleRegion,PlanningMap} from './types';
import {api} from './api';
import {Pager,Panel,Pill} from './components';

export function useObstacleEditor(source:PlanningMap|undefined,disabled:boolean,notify:(message:string,error?:boolean)=>void,reload:()=>Promise<void>){
 const [items,setItems]=useState<ObstacleRegion[]>([]),[selected,setSelected]=useState<string|null>(null),[ring,setRing]=useState(0),[drawing,setDrawing]=useState<number[][]|null>(null),[hole,setHole]=useState(false),[dirty,setDirty]=useState(false),[saving,setSaving]=useState(false),[vertex,setVertex]=useState(0),[page,setPage]=useState(0);
 useEffect(()=>{setItems(structuredClone(source?.obstacles||[]));setSelected(source?.obstacles[0]?.id||null);setRing(0);setDrawing(null);setDirty(false);setVertex(0);setPage(0)},[source?.map_hash,source?.revision]);
 const current=items.find(item=>item.id===selected),points=current?.geometry.coordinates[ring]||[];
 const locked=disabled||saving||!source;
 function select(id:string){setSelected(id);setRing(0);setVertex(0);setDrawing(null)}
 function update(change:(item:ObstacleRegion)=>ObstacleRegion){setItems(all=>all.map(item=>item.id===selected?change(item):item));setDirty(true)}
 function coordinate(index:number,x:number,y:number){
  if(locked||!source)return;
  const [a,b,c,d]=source.bounds;x=Math.max(a,Math.min(c,x));y=Math.max(b,Math.min(d,y));
  setVertex(index);
  update(item=>{const next=structuredClone(item),points=next.geometry.coordinates[ring];points[index]=[x,y];if(index===0)points[points.length-1]=[x,y];return next});
 }
 function point(x:number,y:number){
  if(locked||!source)return;
  const [a,b,c,d]=source.bounds;
  if(x<a||x>c||y<b||y>d){notify('请在地图边界内绘制障碍',true);return}
  setDrawing(all=>[...(all||[]),[Number(x.toFixed(4)),Number(y.toFixed(4))]]);
 }
 function finish(){
  if(locked||!drawing||drawing.length<3)return;
  const closed=[...drawing,[...drawing[0]]];
  if(hole&&current){update(item=>({...item,geometry:{type:'Polygon',coordinates:[...item.geometry.coordinates,closed]}}));setRing(current.geometry.coordinates.length)}
  else{const item:ObstacleRegion={id:'obstacle-'+Date.now().toString(36)+'-'+Math.random().toString(36).slice(2,8),name:'新增障碍 '+(items.filter(item=>item.id.startsWith('obstacle-')).length+1),geometry:{type:'Polygon',coordinates:[closed]}};setItems(all=>[...all,item]);setSelected(item.id);setRing(0);setPage(Math.floor(items.length/6));setDirty(true)}
  setVertex(0);setDrawing(null);
 }
 function startDraw(asHole=false){setHole(asHole);setDrawing([])}
 function insert(index:number,x:number,y:number){if(locked)return;update(item=>{const next=structuredClone(item);next.geometry.coordinates[ring].splice(index+1,0,[x,y]);return next});setVertex(index+1)}
 function removeVertex(){if(locked||points.length<=4)return;update(item=>{const next=structuredClone(item),p=next.geometry.coordinates[ring];p.splice(vertex,1);p[p.length-1]=[...p[0]];return next});setVertex(Math.max(0,vertex-1))}
 function remove(){if(locked||!current)return;setItems(all=>all.filter(item=>item.id!==selected));setSelected(null);setRing(0);setDirty(true)}
 function revert(){setItems(structuredClone(source?.obstacles||[]));setSelected(source?.obstacles[0]?.id||null);setRing(0);setDrawing(null);setDirty(false);setVertex(0)}
 async function save(reset=false){
  if(locked||!source)return;
  setSaving(true);
  try{const result=await api<PlanningMap>('/planning-map',{map_hash:source.map_hash,revision:source.revision,obstacles:items,reset});setItems(structuredClone(result.obstacles));setDirty(false);setDrawing(null);await reload();notify(reset?'已恢复 OpenDRIVE 默认障碍边界':'障碍区域已保存，显示区域与下次规划地图同步更新')}
  catch(error){notify((error as Error).message,true)}finally{setSaving(false)}
 }
 useEffect(()=>{if(!drawing)return;const key=(e:KeyboardEvent)=>{if((e.target as HTMLElement).matches('input,select,textarea'))return;if(e.key==='Escape'){e.preventDefault();setDrawing(null)}if(e.key==='Enter'&&drawing.length>=3){e.preventDefault();finish()}};window.addEventListener('keydown',key);return()=>window.removeEventListener('keydown',key)},[drawing,hole,current,locked]);
 const editor:ObstacleEditor={items,selected,ring,drawing,onSelect:select,onPoint:point,onVertex:coordinate,onInsert:insert,disabled:locked};
 return {editor,source,locked,items,current,points,ring,setRing,vertex,setVertex,page,setPage,dirty,saving,drawing,select,update,startDraw,finish,setDrawing,removeVertex,remove,revert,save};
}

type EditorState=ReturnType<typeof useObstacleEditor>;

export function ObstacleList({edit}:{edit:EditorState}){
 return <Panel title="障碍区域" icon={<VectorSquare size={17}/>} action={<Pill>{edit.items.length} 个</Pill>}><div className="obstacle-actions"><button className="primary" disabled={edit.locked} onClick={()=>edit.startDraw()}><Plus size={14}/>绘制障碍</button><button disabled={edit.locked||!edit.current} onClick={()=>edit.startDraw(true)}>绘制孔洞</button></div><div className="obstacle-list">{edit.items.slice(edit.page*6,edit.page*6+6).map(item=><button className={item.id===edit.current?.id?'selected':''} key={item.id} onClick={()=>edit.select(item.id)}><span className="obstacle-swatch"/><span><strong>{item.name}</strong><small>{item.geometry.coordinates.reduce((n,ring)=>n+ring.length-1,0)} 个顶点 · {item.geometry.coordinates.length-1} 个孔洞</small></span></button>)}{!edit.items.length&&<p>暂无障碍，当前地图范围全部可行驶。</p>}</div><Pager page={edit.page} total={edit.items.length} size={6} onChange={edit.setPage}/><div className="object-note"><VectorSquare size={16}/><span>红色为障碍。编辑外边界或孔洞，可行驶区域随边界同步变化。</span></div></Panel>
}

export function ObstacleInspector({edit,coords}:{edit:EditorState;coords:Coords}){
 const {current,points}=edit,index=Math.min(edit.vertex,Math.max(0,points.length-2)),point=points[index],scale=coords?.x_scale||1;
 const {toX,toY,fromX,fromY}=mapCoordinates(coords);
 return <Panel title="障碍边界编辑" icon={<VectorSquare size={17}/>} action={<Pill>{edit.dirty?'未保存':'已保存'}</Pill>}><div className="obstacle-inspector">
  <div className="obstacle-rule"><span><i className="free"/>可行驶区域</span><span>＝ 地图范围 − 障碍区域</span></div>
  {edit.drawing?<><p className="field-help">依次点击地图添加顶点，至少三个。Enter 完成，Esc 取消；Alt 拖动平移地图。</p><div className="obstacle-actions"><button className="primary" disabled={edit.drawing.length<3||edit.locked} onClick={edit.finish}><Check size={14}/>闭合多边形（{edit.drawing.length}）</button><button disabled={!edit.drawing.length||edit.locked} onClick={()=>edit.setDrawing(all=>all?.slice(0,-1)||[])}><Undo2 size={14}/></button><button onClick={()=>edit.setDrawing(null)}>取消</button></div></>:current?<>
   <label>障碍名称<input aria-label="障碍名称" maxLength={100} value={current.name} disabled={edit.locked} onChange={e=>edit.update(item=>({...item,name:e.target.value}))}/></label>
   <label>编辑边界<select aria-label="编辑边界" value={edit.ring} onChange={e=>{edit.setRing(Number(e.target.value));edit.setVertex(0)}}>{current.geometry.coordinates.map((_,i)=><option value={i} key={i}>{i?'孔洞 '+i:'外边界'}</option>)}</select></label>
   <div className="field-row"><label>顶点序号<input aria-label="顶点序号" type="number" min={1} max={Math.max(1,points.length-1)} value={index+1} onChange={e=>edit.setVertex(Math.max(0,Math.min(points.length-2,Number(e.target.value)-1)))}/></label><label>边界顶点数<span className="readonly-value">{points.length-1}</span></label></div>
   {point&&<div className="field-row"><label>X / m<input aria-label="障碍顶点X" type="number" step=".01" disabled={edit.locked} value={Number(toX(point[0]).toFixed(4))} onChange={e=>edit.editor.onVertex(index,fromX(Number(e.target.value)),point[1])}/></label><label>Y / m<input aria-label="障碍顶点Y" type="number" step=".01" disabled={edit.locked} value={Number(toY(point[1]).toFixed(4))} onChange={e=>edit.editor.onVertex(index,point[0],fromY(Number(e.target.value)))}/></label></div>}
   <div className="obstacle-actions"><button disabled={edit.locked||points.length<=4} onClick={edit.removeVertex}>删除顶点</button>{edit.ring>0&&<button disabled={edit.locked} onClick={()=>{edit.update(item=>({...item,geometry:{type:'Polygon',coordinates:item.geometry.coordinates.filter((_,i)=>i!==edit.ring)}}));edit.setRing(0);edit.setVertex(0)}}>删除孔洞</button>}<button className="danger-text" disabled={edit.locked} onClick={edit.remove}><Trash2 size={14}/>删除区域</button></div>
   <p className="field-help">拖动圆形顶点调整边界；点击边中间的小方点插入顶点。坐标使用{coords?'动捕坐标系':'地图坐标系'}。</p>
  </>:<p className="field-help">在地图或列表中选中障碍，或点击“绘制障碍”。</p>}
  <div className="obstacle-summary"><span>已保存可行驶面积<strong>{edit.source?(edit.source.free_area/(scale*scale)).toFixed(2):'—'} m²</strong></span><span>地图版本<strong>v{edit.source?.revision??'—'}</strong></span></div>
  <div className="obstacle-actions obstacle-save"><button className="primary" disabled={edit.locked||!edit.dirty||!!edit.drawing} onClick={()=>edit.save()}><Save size={15}/>{edit.saving?'保存中…':'保存障碍区域'}</button><button disabled={edit.locked||!edit.dirty} onClick={edit.revert}>撤销更改</button></div>
  <button className="obstacle-reset" disabled={edit.locked} onClick={()=>edit.save(true)}><RotateCcw size={14}/>恢复 OpenDRIVE 默认边界</button>
  {edit.locked&&!edit.saving&&<p className="field-help">车辆停止并连接实时地图后可编辑。</p>}
 </div></Panel>
}
