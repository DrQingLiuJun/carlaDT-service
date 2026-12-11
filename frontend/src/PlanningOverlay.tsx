import {useId} from 'react';
import {ObstacleEditor,PlanningMap,RoadMap} from './types';

export function PlanningOverlay({planning,map,editor,screen,onVertexDown}:{planning:PlanningMap;map:RoadMap;editor?:ObstacleEditor;screen:(x:number,y:number)=>{x:number;y:number};onVertexDown:(index:number,e:React.PointerEvent)=>void}){
 const maskId='planning-free-'+useId().replace(/:/g,'');
 const items=editor?.items||planning.obstacles;
 const path=(rings:number[][][])=>rings.map(ring=>ring.map(([x,y],i)=>{const p=screen(x,y);return `${i?'L':'M'}${p.x},${p.y}`}).join(' ')+' Z').join(' ');
 const [x0,y0,x1,y1]=planning.bounds,a=screen(x0,y0),b=screen(x1,y1),domain={x:a.x,y:a.y,width:b.x-a.x,height:b.y-a.y};
 const selected=items.find(item=>item.id===editor?.selected),ring=selected?.geometry.coordinates[editor?.ring||0];
 return <g data-testid="planning-map-layer">
  <defs><mask id={maskId} maskUnits="userSpaceOnUse" {...domain}><rect {...domain} fill="white"/>{items.map(item=><path key={item.id} d={path(item.geometry.coordinates)} fill="black" fillRule="evenodd"/>)}</mask><pattern id={maskId+'-hatch'} width="9" height="9" patternUnits="userSpaceOnUse" patternTransform="rotate(35)"><path d="M0 0V9" stroke="#f28588" strokeWidth="1.5" opacity=".5"/></pattern></defs>
  <g pointerEvents="none"><rect {...domain} fill="#4bd3a5" fillOpacity=".24" mask={`url(#${maskId})`}/><rect {...domain} fill="none" stroke="#81b1c5" strokeWidth="1" strokeDasharray="5 4"/>
   {(map.lanes||[]).filter(lane=>lane.type.toLowerCase()==='driving').map(lane=><g key={lane.id}><path d={path([lane.polygon])} fill="none" stroke="#79baff" strokeWidth=".85" opacity=".65"/><path d={path([lane.center]).replace(/ Z$/,'')} fill="none" stroke="#acd0ff" strokeWidth="1.1" strokeDasharray="5 4" opacity=".8"/></g>)}
  </g>
  <g data-testid="obstacle-polygons">{items.map(item=><g key={item.id} data-obstacle-id={item.id} onPointerDown={e=>{if(editor&&!editor.disabled&&editor.drawing===null){e.stopPropagation();editor.onSelect(item.id)}}} style={{pointerEvents:editor&&!editor.disabled&&editor.drawing===null?'auto':'none',cursor:editor?'pointer':undefined}}><path d={path(item.geometry.coordinates)} fill={item.id===editor?.selected?'#ef7774':'#dd6674'} fillOpacity={item.id===editor?.selected?0.35:0.2} fillRule="evenodd" stroke={item.id===editor?.selected?'#ffd29c':'#e58189'} strokeWidth={item.id===editor?.selected?2:1}/><path d={path(item.geometry.coordinates)} fill={`url(#${maskId}-hatch)`} fillRule="evenodd" pointerEvents="none"/></g>)}</g>
  {editor&&ring&&editor.drawing===null&&<g data-testid="obstacle-handles">{ring.slice(0,-1).map(([x,y],index)=>{const p=screen(x,y),next=ring[index+1],mid=screen((x+next[0])/2,(y+next[1])/2);return <g key={index}><circle data-testid="obstacle-vertex" data-index={index} cx={p.x} cy={p.y} r="4.5" fill="#111923" stroke="#ffcc92" strokeWidth="1.8" style={{cursor:editor.disabled?'default':'grab'}} onPointerDown={e=>{if(!editor.disabled)onVertexDown(index,e)}}/><rect data-testid="obstacle-midpoint" x={mid.x-2.5} y={mid.y-2.5} width="5" height="5" fill="#ffcc92" opacity=".7" style={{cursor:'copy'}} onPointerDown={e=>{e.stopPropagation();if(!editor.disabled)editor.onInsert(index,(x+next[0])/2,(y+next[1])/2)}}/></g>})}</g>}
  {editor?.drawing&&<g pointerEvents="none" data-testid="obstacle-drawing"><path d={path([editor.drawing])} fill="#f1737333" stroke="#ffcc92" strokeWidth="2" strokeDasharray="5 4"/>{editor.drawing.map(([x,y],index)=>{const p=screen(x,y);return <circle key={index} cx={p.x} cy={p.y} r="4" fill="#ffcc92"/>})}</g>}
 </g>
}
