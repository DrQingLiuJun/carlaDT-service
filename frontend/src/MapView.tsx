import {useEffect,useRef,useState} from 'react';
import {Plus,Minus,Expand,Minimize,LocateFixed,Layers,MousePointer2,Move,Flag,MapPin,Map as MapIcon} from 'lucide-react';
import {RoadMap,Snapshot,Trace,ActorConfig,PlanningMap,ObstacleEditor,Coords,targetPoses} from './types';
import {C,carName} from './components';
import {hautBasemap,visualBounds} from './visualBasemap';
import {PlanningOverlay} from './PlanningOverlay';
import {mapCoordinates} from './mapCoordinates';

type View={x:number;y:number;scale:number};

// Top-view envelope from the ROSMASTER A1 CAD, simplified to 0.6 mm.
// Vertices are fractions of the full specified length and tyre-to-tyre width.
const physicalOutline = [
    [-.5,.37246],[-.49859,-.5],[.43829,-.5],[.5,-.13726],
    [.5,.13725],[.43752,.49848],[-.4964,.5],[-.5,.49454],
];
export function MapView({map,snapshot,traces,actors=[],onPick,pick=null,compact=false,pickYaw=90,selectedActorId='ego',selectedTargetId,coords,mode='virtual',planningMap,obstacleEditor}:{map:RoadMap;snapshot:Snapshot;traces:Trace[];actors?:ActorConfig[];onPick?:(x:number,y:number,yaw:number)=>void;pickYaw?:number;selectedActorId?:string;selectedTargetId?:string;pick?:string|null;compact?:boolean;coords?:Coords;mode?:string;planningMap?:PlanningMap;obstacleEditor?:ObstacleEditor}){
 const bounds=visualBounds(map.name)||map.bbox;const visual=map.name==='HAUT_Map';
 const root=useRef<HTMLDivElement>(null),svg=useRef<SVGSVGElement>(null);const [size,setSize]=useState({w:0,h:0});
 const [view,setView]=useState<View>({x:-3,y:-67,scale:3});const [full,setFull]=useState(false),[layers,setLayers]=useState(true);const drag=useRef<{x:number;y:number;view:View}|null>(null);const [mouse,setMouse]=useState({x:0,y:0});
 useEffect(()=>{if(!root.current)return;const ro=new ResizeObserver(([entry])=>{const{width,height}=entry.contentRect;setSize({w:width,h:height});});ro.observe(root.current);return()=>ro.disconnect()},[]);
 const poseDrag=useRef<{x:number;y:number;px:number;py:number;ex:number;ey:number}|null>(null);const [posePreview,setPosePreview]=useState<{x:number;y:number;ex:number;ey:number}|null>(null);
 const [planningLayer,setPlanningLayer]=useState(()=>localStorage.getItem('carladt-planning-layer')==='1');
 const vertexDrag=useRef<number|null>(null),drawingClick=useRef<{x:number;y:number}|null>(null);
 const showPlanning=planningLayer||!!obstacleEditor;
 const fitKey=useRef(''),autoFit=useRef(true);
 useEffect(()=>{if(size.w<50||size.h<50)return;const key=map.name+map.source+map.bbox.join(',');if(fitKey.current!==key){fitKey.current=key;autoFit.current=true}if(!autoFit.current)return;const[a,b,c,d]=bounds;setView({x:(a+c)/2,y:(b+d)/2,scale:Math.max(.1,Math.min((size.w-90)/Math.max(1,c-a),(size.h-120)/Math.max(1,d-b)))})},[map,size.w,size.h]);
 const screen=(x:number,y:number)=>({x:size.w/2+(x-view.x)*view.scale,y:size.h/2+(y-view.y)*view.scale});
 const world=(x:number,y:number)=>({x:view.x+(x-size.w/2)/view.scale,y:view.y+(y-size.h/2)/view.scale});
 // 所有地图文字先收集，最后统一做碰撞检测再摆位，避免互相遮挡
 const labelQueue:{ax:number;ay:number;text:string;color:string;bold?:boolean}[]=[];
 // 车辆离线时，其起终点不再显示（虚实同步/物理模式下才有意义）
 const actorOffline=(id:string)=>{if(mode==='virtual')return false;const v=(snapshot.physical_fleet||[]).find(x=>x.id===carName(id));return !!v&&!v.online&&!v.pose_valid};
 function targetMarkers(a:ActorConfig){
  const plan=snapshot.planned_goals?.[a.id];
  return targetPoses(a).map((point,index,points)=>{
   const requested=[point.x,point.y,point.yaw], selected=a.id===selectedActorId&&point.id===selectedTargetId;
   const matches=index===points.length-1&&plan&&requested.every((v,i)=>Math.abs(v-plan.requested[i])<1e-5);
   const pose=matches&&!selected?plan.actual:requested;
   const shifted=Math.hypot(pose[0]-point.x,pose[1]-point.y)>1e-5||Math.abs(((pose[2]-point.yaw+540)%360)-180)>.5;
   return {key:'target:'+point.id,x:pose[0],y:pose[1],yaw:pose[2],label:`目标点 ${index+1}`,selected,shifted,target:true};
  });
 }
 function startMarker(a:ActorConfig){
  const plan=snapshot.planned_starts?.[a.id],requested=[a.x,a.y,a.yaw];
  const matches=plan&&requested.every((v,i)=>Math.abs(v-plan.requested[i])<.02),pose=matches?plan.actual:requested;
  const shifted=matches&&Math.hypot(pose[0]-a.x,pose[1]-a.y)>1e-5;
  return {key:'start',x:pose[0],y:pose[1],yaw:pose[2],label:shifted?'起点（已内移）':'起点',selected:false,shifted:false,target:false};
 }
 function renderPoses(a:ActorConfig){
  const markers=[startMarker(a),...targetMarkers(a)].sort((a,b)=>Number(a.selected)-Number(b.selected));
  return <g key={a.id}>{markers.map(q=>{
   const p=screen(q.x,q.y),len=Math.max(19,Math.min(50,3*view.scale));
   if(p.x<0||p.x>size.w||p.y<0||p.y>size.h)return null;
   const name=carName(a.id)+' '+q.label, color=q.selected?'#a8d9ff':C.reference;
   if((q.target&&onPick)||a.id===selectedActorId||view.scale>14)labelQueue.push({ax:p.x+8,ay:p.y-10,text:name,color,bold:q.selected});
   return <g key={q.key} data-target-marker={q.target?name:undefined} data-selected={q.target?q.selected:undefined} opacity={a.id===selectedActorId?1:.72} transform={`translate(${p.x} ${p.y}) rotate(${q.yaw})`}>
    <title>{name}{q.shifted?'（已调整）':''}</title>{q.selected&&<circle r="8" fill="none" stroke={color} strokeWidth="1.5"/>}
    <circle r={q.selected?5:4} fill={color}/><path d={`M0 0H${len}M${len-7} -5L${len} 0 ${len-7} 5`} fill="none" stroke={color} strokeWidth={q.selected?2.5:2}/>
   </g>;
  })}</g>;
 }
 function renderLabels(list:typeof labelQueue){
  const boxes:{x:number;y:number;w:number;h:number}[]=[];
  const width=(t:string)=>{let w=0;for(const ch of t)w+=/[\u4e00-\u9fa5]/.test(ch)?13.2:7.4;return w};
  const cands=[[0,0],[0,-19],[0,19],[0,-38],[0,38],[72,0],[-72,0],[104,0],[-104,0],[0,-57],[0,57],[-42,-28],[42,-28],[-42,28],[42,28],[0,-76],[0,76],[-72,-19],[72,-19],[-72,19],[72,19]];
  return <g aria-label="地图标注">{list.map((it,i)=>{
   const w=width(it.text),h=15;let place:{x:number;y:number}|null=null;
   for(const [dx,dy] of cands){const box={x:it.ax+dx,y:it.ay+dy-12,w,h};
    if(!boxes.some(b=>!(box.x+box.w<b.x||b.x+b.w<box.x||box.y+box.h<b.y||b.y+b.h<box.y))){place={x:it.ax+dx,y:it.ay+dy};boxes.push(box);break}}
   let at=place||{x:it.ax,y:it.ay};
   // 贴边时把文字拉回可视区，避免被地图边缘裁掉
   at={x:Math.min(Math.max(at.x,6),Math.max(6,size.w-w-6)),y:Math.min(Math.max(at.y,16),Math.max(16,size.h-8))};
   return <text key={i} x={at.x} y={at.y} fill={it.color} fontSize="14" fontWeight={it.bold?600:400} paintOrder="stroke" stroke="#111923" strokeWidth="4">{it.text}</text>})}</g>
 }
 function zoom(factor:number,px=size.w/2,py=size.h/2){autoFit.current=false;setView(v=>{const scale=Math.min(35,Math.max(.1,v.scale*factor));return{x:v.x+(px-size.w/2)/v.scale-(px-size.w/2)/scale,y:v.y+(py-size.h/2)/v.scale-(py-size.h/2)/scale,scale}})}
 useEffect(()=>{const el=svg.current;if(!el)return;const fn=(e:WheelEvent)=>{e.preventDefault();const b=el.getBoundingClientRect();zoom(Math.exp(-e.deltaY*.0015),e.clientX-b.left,e.clientY-b.top)};el.addEventListener('wheel',fn,{passive:false});return()=>el.removeEventListener('wheel',fn)},[size.w,size.h]);
 useEffect(()=>{const fn=()=>setFull(document.fullscreenElement===root.current);const esc=(e:KeyboardEvent)=>{if(e.key==='Escape')setFull(false)};document.addEventListener('fullscreenchange',fn);window.addEventListener('keydown',esc);return()=>{document.removeEventListener('fullscreenchange',fn);window.removeEventListener('keydown',esc)}},[]);
 const fit=()=>{autoFit.current=true;const[a,b,c,d]=bounds;setView({x:(a+c)/2,y:(b+d)/2,scale:Math.min((size.w-100)/(c-a),(size.h-100)/(d-b))})};
 const path=(pts:number[][],breakLen=0)=>{
  const ok=pts.filter(([x,y])=>Number.isFinite(x)&&Number.isFinite(y));
  let last:number[]|null=null;
  return ok.map(([x,y])=>{const p=screen(x,y);
   // 车辆瞬移（重置/重新生成/动捕跳变）时断开，避免拉出一条直线
   let jump=false;
   if(breakLen>0&&last){jump=Math.hypot(x-last[0],y-last[1])>breakLen}
   last=[x,y];
   return `${jump?'M':'L'}${p.x.toFixed(1)},${p.y.toFixed(1)}`}).join(' ').replace(/^L/,'M')};
 const trail=traces.filter(p=>p.t<=snapshot.t+.001);
 // 逐车轨迹：每帧记录的各车位置按 id 汇总成折线
 const collectTrails=(pick:(p:Trace)=>Record<string,[number,number]>|undefined)=>{
  const out:Record<string,[number,number][]>={};
  for(const row of trail){const m=pick(row);if(!m)continue;
   for(const k of Object.keys(m)){const pt=m[k];if(!pt||!Number.isFinite(pt[0])||!Number.isFinite(pt[1]))continue;(out[k]=out[k]||[]).push(pt)}}
  return out};
 const vTrails=collectTrails(p=>p.vtrail),pTrails=collectTrails(p=>p.ptrail);
 const hasPerCar=Object.keys(vTrails).length>0||Object.keys(pTrails).length>0;const ref=snapshot.reference_path?.length?snapshot.reference_path:traces.map(p=>[p.rx??p.vx,p.ry??p.vy]);
 function vehicle(
  a:{x:number;y:number;yaw:number;id?:string;length?:number;width?:number}|null,
  color:string, label:string, outline=false, physical=false,
 ){
  if(!a)return null;
  const p=screen(a.x,a.y),l=(a.length||5.56)*view.scale,w=(a.width||2.15)*view.scale;
  labelQueue.push({ax:p.x+l/2+8,ay:p.y+(outline||(mode==='synchronized'&&physical)?-12:16),text:label,color,bold:true});
  const fillOpacity=mode==='synchronized' && physical ? .78 : 1;
  return <g key={label}><g transform={`translate(${p.x} ${p.y}) rotate(${a.yaw*180/Math.PI})`}>
   {physical?
    <polygon data-testid="physical-footprint" points={physicalOutline.map(([u,v])=>`${u*l},${v*w}`).join(' ')}
     fill={color} fillOpacity={fillOpacity}/>:
    <rect x={-l/2} y={-w/2} width={l} height={w} rx={Math.min(3,view.scale*.5)}
     fill={outline?'#6ba5ff18':color} stroke={color} strokeWidth={outline?2:1.2}/>}
   {!outline&&<>
    <rect x={-l*.12} y={-w*.35} width={l*.35} height={w*.7} rx="1" fill="#17202e" opacity=".8"/>
    <path d={`M${l*.31},${-w*.27} L${l*.4},0 L${l*.31},${w*.27}`} fill="none" stroke="#fff" opacity=".8"/>
   </>}
  </g></g>;
 }
 const nice=(target:number)=>{
  const p=10**Math.floor(Math.log10(target));
  return ([1,2,5,10].find(n=>n*p>=target)||10)*p;
 };
 const {toX:toMx,toY:toMy,fromX,fromY}=mapCoordinates(coords);
 const xScale=coords?.x_scale??1,yScale=coords?.y_scale??1;
 const origin=screen(fromX(0),fromY(0)),positiveYUp=!!coords&&coords.y_sign<0;
 const tick=nice(90/(view.scale*xScale));
 const gridX=tick*xScale*view.scale,gridY=tick*yScale*view.scale;
 const gridStart=(originPx:number,step:number)=>((originPx%step)+step)%step;
 const gx=gridStart(origin.x,gridX),gy=gridStart(origin.y,gridY);
 const tickDigits=Math.max(0,-Math.floor(Math.log10(tick)));
 const tickLabel=(value:number)=>(Math.abs(value)<tick/2?0:value).toFixed(tickDigits);
 const lanes=map.lanes||[],surroundings=lanes.filter(l=>l.type.toLowerCase()!=='driving');
 const driving=lanes.filter(l=>l.type.toLowerCase()==='driving');
 const scaleMeters=nice(70/(view.scale*xScale));
 const polygon=(pts:number[][])=>path(pts)+' Z';
 function pointerDown(e:React.PointerEvent<SVGSVGElement>){
  if(e.button!==0)return;
  e.preventDefault();window.getSelection()?.removeAllRanges();
  const rect=e.currentTarget.getBoundingClientRect(),px=e.clientX-rect.left,py=e.clientY-rect.top,p=world(px,py);
  if(obstacleEditor?.drawing&&!obstacleEditor.disabled&&!e.altKey){drawingClick.current={x:px,y:py};e.currentTarget.setPointerCapture(e.pointerId);return}
  if(pick&&onPick){poseDrag.current={x:p.x,y:p.y,px,py,ex:p.x,ey:p.y};setPosePreview({x:p.x,y:p.y,ex:p.x+3*Math.cos(pickYaw*Math.PI/180),ey:p.y+3*Math.sin(pickYaw*Math.PI/180)});e.currentTarget.setPointerCapture(e.pointerId);return}
  autoFit.current=false;drag.current={x:e.clientX,y:e.clientY,view};e.currentTarget.setPointerCapture(e.pointerId);
 }
 function pointerMove(e:React.PointerEvent<SVGSVGElement>){
  const rect=e.currentTarget.getBoundingClientRect(),p=world(e.clientX-rect.left,e.clientY-rect.top);setMouse(p);
  if(vertexDrag.current!==null&&obstacleEditor){obstacleEditor.onVertex(vertexDrag.current,p.x,p.y);return}
  if(poseDrag.current){poseDrag.current.ex=p.x;poseDrag.current.ey=p.y;setPosePreview({...poseDrag.current});return}
  if(drag.current){const d=drag.current;setView({...d.view,x:d.view.x-(e.clientX-d.x)/d.view.scale,y:d.view.y-(e.clientY-d.y)/d.view.scale})}
 }
 function pointerUp(e:React.PointerEvent<SVGSVGElement>){
  if(drawingClick.current&&obstacleEditor){const rect=e.currentTarget.getBoundingClientRect(),px=e.clientX-rect.left,py=e.clientY-rect.top;if(Math.hypot(px-drawingClick.current.x,py-drawingClick.current.y)<6){const p=world(px,py);obstacleEditor.onPoint(p.x,p.y)}}
  const d=poseDrag.current;if(d&&onPick){const yaw=Math.hypot(d.ex-d.x,d.ey-d.y)*view.scale>=6?Math.atan2(d.ey-d.y,d.ex-d.x)*180/Math.PI:pickYaw;onPick(d.x,d.y,yaw)}
  vertexDrag.current=null;drawingClick.current=null;poseDrag.current=null;setPosePreview(null);drag.current=null;
 }
 return <div className={'map-view '+(compact?'compact-map':'')+(pick?' picking':'')+(full?' map-expanded':'')} ref={root} data-testid="map-view" data-scale={view.scale.toFixed(6)} data-view-x={view.x} data-view-y={view.y} data-width={size.w} data-height={size.h}>
  <svg ref={svg} width="100%" height="100%" role="img" aria-label="CARLA实时地图，可拖动并滚轮缩放" onPointerDown={pointerDown} onPointerMove={pointerMove} onPointerUp={pointerUp} onPointerCancel={()=>{vertexDrag.current=null;drawingClick.current=null;poseDrag.current=null;setPosePreview(null);drag.current=null}}>
   <defs>{map.crosswalks?.map((pts,i)=>{let a=pts[0],b=pts[1],longest=0;pts.forEach((p,j)=>{const q=pts[(j+1)%pts.length],d=Math.hypot(q[0]-p[0],q[1]-p[1]);if(d>longest){longest=d;a=p;b=q}});return <pattern key={i} id={'crosswalk'+i} width={.9*view.scale} height={.9*view.scale} patternUnits="userSpaceOnUse" patternTransform={`rotate(${Math.atan2(b[1]-a[1],b[0]-a[0])*180/Math.PI})`}><rect width={.45*view.scale} height={.9*view.scale} fill="#d7dce1"/></pattern>})}<pattern id="mapgrid" x={gx} y={gy} width={gridX} height={gridY} patternUnits="userSpaceOnUse"><path d={`M${gridX} 0H0V${gridY}`} fill="none" stroke="#243041" strokeWidth=".6"/><circle cx="0" cy="0" r="1.2" fill="#344258"/></pattern><radialGradient id="mapglow"><stop offset="0" stopColor="#23344b" stopOpacity=".3"/><stop offset="1" stopColor="#101720" stopOpacity="0"/></radialGradient></defs>
   <rect width="100%" height="100%" fill="#111923"/><rect width="100%" height="100%" fill="url(#mapgrid)"/><rect width="100%" height="100%" fill="url(#mapglow)"/>
   {visual&&(()=>{const b=hautBasemap,p=screen(-b.originX/b.scale,-b.originY/b.scale);return <image data-testid="visual-basemap" href={b.url} x={p.x} y={p.y} width={b.width/b.scale*view.scale} height={b.height/b.scale*view.scale} preserveAspectRatio="none"/>})()}
   <g data-testid="road-network" style={visual?{display:'none'}:undefined}>
    {surroundings.map(l=><path key={l.id} d={polygon(l.polygon)} fill={l.type==='Sidewalk'?'#46514f':l.type==='Parking'?'#303b48':'#22312f'} stroke="none"/>)}
    {driving.map(l=><path key={l.id} d={polygon(l.polygon)} fill="#354150"/>)}
    {driving.flatMap(l=>l.markings.map((m,i)=><path key={l.id+'m'+i} d={path(m.points)} fill="none" stroke={m.color==='Yellow'?'#d5bd78':'#b8c3ce'} strokeWidth={Math.max(.6,.12*view.scale)} opacity=".85" strokeDasharray={m.type.includes('Broken')?`${2*view.scale} ${2*view.scale}`:undefined}/>))}
    {map.crosswalks?.map((pts,i)=><path key={'cross'+i} d={polygon(pts)} fill={`url(#crosswalk${i})`} opacity=".8"/>)}
    {view.scale>2&&driving.flatMap(l=>l.arrows.map(([x,y,yaw],i)=>{const p=screen(x,y);return <path key={l.id+'a'+i} transform={`translate(${p.x} ${p.y}) rotate(${yaw*180/Math.PI}) scale(${view.scale})`} d="M-1.2 0H1.2M.3-.65L1.2 0 .3 .65" fill="none" stroke="#bec7d1" strokeWidth=".14" opacity=".65"/>}))}
   </g>
   {showPlanning&&planningMap&&<PlanningOverlay planning={planningMap} map={map} editor={obstacleEditor} screen={screen} onVertexDown={(index,e)=>{e.stopPropagation();e.preventDefault();vertexDrag.current=index;svg.current?.setPointerCapture(e.pointerId)}}/>}
   <g aria-label={coords?"动捕坐标网格":"世界坐标网格"} fill="#76889d" fontSize="13.5">{Array.from({length:Math.ceil(size.w/gridX)},(_,i)=>{const x=gx+i*gridX;if(x<18||x>size.w-70)return null;return <text key={i} x={x+4} y={size.h-105}>X {tickLabel(toMx(world(x,0).x))}</text>})}{Array.from({length:Math.ceil(size.h/gridY)},(_,i)=>{const y=gy+i*gridY;if(y<115||y>size.h-115)return null;return <text key={i} x={size.w-64} y={y-4}>Y {tickLabel(toMy(world(0,y).y))}</text>})}</g>
   {layers&&<>{hasPerCar&&Object.keys(snapshot.reference_routes||{}).length>0
 ?Object.entries(snapshot.reference_routes||{}).map(([k,pts])=><path key={'r'+k} d={path(pts)} fill="none" stroke={C.reference} strokeWidth="2" opacity=".75"/>)
 :<path d={path(ref)} fill="none" stroke={C.reference} strokeWidth="2" opacity=".75"/>}
{mode!=='physical'&&(hasPerCar
 ?Object.entries(vTrails).map(([k,pts])=><path key={'v'+k} d={path(pts,0.6)} fill="none" stroke={C.virtual} strokeWidth="2.3"/>)
 :<path d={path(trail.map(p=>[p.vx,p.vy]),0.6)} fill="none" stroke={C.virtual} strokeWidth="2.3"/>)}
{hasPerCar
 ?Object.entries(pTrails).map(([k,pts])=><path key={'p'+k} d={path(pts,0.6)} fill="none" stroke={C.physical} strokeWidth="2" strokeDasharray="5 4"/>)
 :<path d={path(trail.map(p=>[p.px,p.py]),0.6)} fill="none" stroke={C.physical} strokeWidth="2" strokeDasharray="5 4"/>}
   {(onPick||mode!=='physical')&&actors.filter(a=>onPick||!actorOffline(a.id)).map(renderPoses)}
   </>}
   {posePreview&&(()=>{const a=screen(posePreview.x,posePreview.y),b=screen(posePreview.ex,posePreview.ey),angle=Math.atan2(b.y-a.y,b.x-a.x)*180/Math.PI,len=Math.hypot(b.x-a.x,b.y-a.y);return <g data-testid="pose-direction-preview"><circle cx={a.x} cy={a.y} r="6" fill={C.reference}/><g transform={`translate(${a.x} ${a.y}) rotate(${angle})`}><path d={`M0 0H${len}M${len-10} -6L${len} 0 ${len-10} 6`} fill="none" stroke={C.reference} strokeWidth="3"/></g><text x={a.x+10} y={a.y-12} fill={C.reference} fontSize="14">{angle.toFixed(1)}°</text></g>})()}
   {mode!=='physical'&&<g data-testid="virtual-vehicles">{snapshot.obstacles?.map(a=>vehicle(a,C.virtual,carName(a.id||'')+(mode==='synchronized'?'（虚拟）':'')))}{vehicle(snapshot.virtual,C.virtual,mode==='synchronized'?'Rcar1（虚拟）':'Rcar1')}</g>}
   {mode!=='virtual'&&<g data-testid="physical-vehicles">{(snapshot.physical_fleet||[]).filter(v=>v.x!=null&&v.y!=null&&v.yaw!=null).map(v=>vehicle({x:v.x as number,y:v.y as number,yaw:v.yaw as number,length:v.length??(coords?.physical_vehicle_m?.[0]??.2778)*(coords?.x_scale??15.5),width:v.width??(coords?.physical_vehicle_m?.[1]??.2014)*(coords?.y_scale??15.5)},v.online?C.physical:C.muted,v.label+(v.online?(mode==='synchronized'?'（物理）':''):'（离线）'),false,true))}</g>}
   {coords&&origin.x>=0&&origin.x<=size.w&&origin.y>=0&&origin.y<=size.h&&
     <g data-testid="mocap-origin" transform={`translate(${origin.x} ${origin.y})`} pointerEvents="none">
      <title>动捕原点 (0, 0) · Rcar1 与 Rcar3 车道中心配准</title>
      <circle r={7} fill="#162638" stroke="#b2d6fb" strokeWidth={1.4}/>
      <path d="M-10 0H10M0-10V10" stroke="#b2d6fb" strokeWidth={1.4}/>
      <text x={13} y={-8} fill="#d6e9ff" fontSize={14} paintOrder="stroke" stroke="#111923" strokeWidth={3}>(0, 0)</text>
     </g>}
   {renderLabels(labelQueue)}
   <g transform={`translate(${size.w-65},85)`}>
    <path d={positiveYUp?"M0 0V-28L-4 -20M0-28L4-20M0 0H28L20 -4M28 0L20 4":
      "M0 0V28L-4 20M0 28L4 20M0 0H28L20 -4M28 0L20 4"} stroke="#a7b8ce" fill="none"/>
    <text x={positiveYUp?-28:-6} y={positiveYUp?-21:45} fill="#b7c6d9" fontSize={14}>+Y</text>
    <text x="32" y="5" fill="#b7c6d9" fontSize={14}>+X</text>
   </g>
  </svg>
  <div className="map-caption"><span className="live-dot"/>{map.name}<span className="map-source">{coords?'动捕坐标':(visual?'视觉路网':map.source)} · m</span></div>
  {showPlanning&&<div className="planning-legend"><span><i className="free"/>可行驶区域</span><span><i className="blocked"/>障碍区域</span><span><i className="network"/>OpenDRIVE</span><small>{planningMap?(obstacleEditor?"编辑预览 · 保存后生效":"虚线框内 · v"+planningMap.revision):"规划地图未载入"}</small></div>}
  <div className="map-tools"><button aria-label="地图放大" onClick={()=>zoom(1.3)}><Plus size={17}/></button><button aria-label="地图缩小" onClick={()=>zoom(1/1.3)}><Minus size={17}/></button><span/><button aria-label="地图适应全图" onClick={fit}><LocateFixed size={17}/></button><button aria-label="显示可行驶区域" title="可行驶区域 / OpenDRIVE / 障碍区域" aria-pressed={showPlanning} className={showPlanning?"active":""} onClick={()=>{const next=!planningLayer;setPlanningLayer(next);localStorage.setItem("carladt-planning-layer",next?"1":"0")}}><MapIcon size={17}/></button><button aria-label="切换轨迹图层" aria-pressed={layers} className={layers?'active':''} onClick={()=>setLayers(!layers)}><Layers size={17}/></button><button aria-label={full?'退出地图全屏':'地图全屏'} onClick={()=>{if(full){setFull(false);if(document.fullscreenElement)document.exitFullscreen().catch(()=>{})}else{setFull(true);root.current?.requestFullscreen().catch(()=>{})}}}>{full?<Minimize size={17}/>:<Expand size={17}/>}</button></div>
  <div className="map-scale"><span>{scaleMeters.toFixed(coords?2:0)} m</span><i style={{width:scaleMeters*xScale*view.scale}}/></div>
  <div className="map-bottom"><div className="map-legend">{mode!=='physical'&&<span><i style={{background:C.virtual}}/>CARLA 虚拟车</span>}{mode!=='virtual'&&<span><i style={{background:C.physical}}/>ROS 物理车</span>}<span><i className="line" style={{background:`repeating-linear-gradient(90deg,${C.physical} 0 4px,transparent 4px 7px)`}}/>物理车轨迹</span><span><i className="line" style={{background:C.virtual}}/>虚拟车轨迹</span><span><i className="line" style={{background:C.reference}}/>参考轨迹</span></div><span className="map-coordinates">X {toMx(mouse.x).toFixed(2)} · Y {toMy(mouse.y).toFixed(2)}</span></div>
  <div className="map-hint">{pick?<><MapPin size={14}/>{pick==='goal'?(selectedTargetId?'修改目标点':'新增目标点'):'修改起点'}</>:<><Move size={14}/>拖动平移 · 滚轮缩放</>}</div>
 </div>
}
