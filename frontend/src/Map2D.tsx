import {useEffect,useMemo,useRef,useState} from 'react';
import {trajectoryPosition} from './motion.mjs';
import {visualDimensions} from './visualDimensions';
import {displayTime,type ClockAnchor,type Selection} from './Scene';
import type {Cargo,Cell,Heatmap,Snapshot,WarehouseMap} from './types';

type Props={map:WarehouseMap;config:Record<string,unknown>|undefined;snapshot:Snapshot|null;anchor:React.MutableRefObject<ClockAnchor|null>;showCargo:boolean;showRobots:boolean;showPaths:boolean;showReservations:boolean;showTraffic:boolean;trafficOffset:number;heatmap:Heatmap|null;onSelect:(value:Selection|null)=>void;lang:'zh'|'en'};
const colors:Record<string,string>={A:'#274555',S:'#385562',I:'#347f91',O:'#b67a50',C:'#a68648',X:'#172938'};
function cargoCell(cargo:Cargo,map:WarehouseMap):Cell|null {
 if(cargo.cell)return cargo.cell;
 if(cargo.state==='AT_INBOUND'||cargo.state==='AT_OUTBOUND'){
  const id=cargo.state==='AT_INBOUND'?cargo.inbound_port:cargo.outbound_port;
  const facility=map.facilities.find(item=>item.id===id);return facility?[facility.row,facility.col]:null;
 }
 return null;
}
export function Map2D({map,config,snapshot,anchor,showCargo,showRobots,showPaths,showReservations,showTraffic,trafficOffset,heatmap,onSelect,lang}:Props){
 const nodes=useRef(new Map<string,SVGGElement>());const scale=map.cellSizeMeters;const dimensions=visualDimensions(config);
 const svg=useRef<SVGSVGElement>(null);const drag=useRef<{x:number;y:number;box:[number,number,number,number];moved:boolean}|null>(null);
 const [viewBox,setViewBox]=useState<[number,number,number,number]>([-.45,-.45,map.cols+.9,map.rows+.9]);
 useEffect(()=>{setViewBox([-.45,-.45,map.cols+.9,map.rows+.9])},[map]);
 useEffect(()=>{const element=svg.current;if(!element)return;
  const zoom=(event:WheelEvent)=>{event.preventDefault();const rect=element.getBoundingClientRect();
   setViewBox(old=>{const ratio=Math.exp(Math.max(-1,Math.min(1,event.deltaY*.001)));
    const width=Math.max((map.cols+.9)*.12,Math.min((map.cols+.9)*4,old[2]*ratio));const factor=width/old[2];
    const pixelScale=Math.min(rect.width/old[2],rect.height/old[3]);
    const offsetX=(rect.width-old[2]*pixelScale)/2,offsetY=(rect.height-old[3]*pixelScale)/2;
    const x=old[0]+(event.clientX-rect.left-offsetX)/pixelScale,y=old[1]+(event.clientY-rect.top-offsetY)/pixelScale;
    return [x-(x-old[0])*factor,y-(y-old[1])*factor,width,old[3]*factor];});};
  element.addEventListener('wheel',zoom,{passive:false});return()=>element.removeEventListener('wheel',zoom);
 },[map]);
 const fixed=useMemo(()=>Object.values(snapshot?.cargo||{}).filter(c=>['STORED','AT_INBOUND','AT_OUTBOUND'].includes(c.state)),[snapshot]);
 useEffect(()=>{let frame=0;let active=true;
  const tick=()=>{if(!active)return;for(const [id,robot] of Object.entries(snapshot?.robots||{})){
   const pos=robot.trajectory?trajectoryPosition(robot.trajectory,displayTime(anchor.current)):robot.position;
   nodes.current.get(id)?.setAttribute('transform',`translate(${pos[1]/scale} ${pos[0]/scale})`);
  }frame=requestAnimationFrame(tick)};frame=requestAnimationFrame(tick);return()=>{active=false;cancelAnimationFrame(frame)};
 },[anchor,scale,snapshot]);
 const keySelect=(event:React.KeyboardEvent,selection:Selection)=>{if(event.key==='Enter'||event.key===' '){event.preventDefault();onSelect(selection)}};
 return <svg ref={svg} className="map-2d" viewBox={viewBox.join(' ')} role="group" aria-label={lang==='zh'?'仓库俯视图':'Warehouse top view'}
  onPointerDown={event=>{if((event.target as Element).closest('[role=button]'))return;drag.current={x:event.clientX,y:event.clientY,box:viewBox,moved:false};event.currentTarget.setPointerCapture(event.pointerId)}}
  onPointerMove={event=>{const current=drag.current;if(!current)return;const rect=event.currentTarget.getBoundingClientRect();
   const pixelScale=Math.min(rect.width/current.box[2],rect.height/current.box[3]);const dx=event.clientX-current.x,dy=event.clientY-current.y;
   if(Math.abs(dx)+Math.abs(dy)>3)current.moved=true;
   setViewBox([current.box[0]-dx/pixelScale,current.box[1]-dy/pixelScale,current.box[2],current.box[3]])}}
  onPointerUp={event=>{if(drag.current&&!drag.current.moved)onSelect(null);drag.current=null;if(event.currentTarget.hasPointerCapture(event.pointerId))event.currentTarget.releasePointerCapture(event.pointerId)}}
  onPointerCancel={()=>{drag.current=null}}>
  <rect x="-.45" y="-.45" width={map.cols+.9} height={map.rows+.9} fill="#0c1e2b"/>
  {map.grid.flatMap((row,r)=>[...row].map((kind,c)=><rect key={`${r}:${c}`} x={c+.02} y={r+.02} width=".96" height=".96" fill={colors[kind]||colors.A}/>))}
  {map.facilities.map(f=><g key={f.id}><rect x={f.col+.15} y={f.row+.15} width=".7" height=".7" rx=".08" fill={f.type==='INBOUND'?'#57b4c9':f.type==='OUTBOUND'?'#e2a072':'#e2bc6c'}/><text x={f.col+.5} y={f.row+.57} textAnchor="middle" className="map-label facility-text">{f.id}</text></g>)}
  {showCargo&&fixed.map(c=>{const cell=cargoCell(c,map);if(!cell)return null;return <g key={c.cargo_id} transform={`translate(${cell[1]+.5} ${cell[0]+.5})`} role="button" tabIndex={0} aria-label={`${lang==='zh'?'货物':'Cargo'} ${c.cargo_id}`} onClick={event=>{event.stopPropagation();onSelect({kind:'cargo',id:c.cargo_id})}} onKeyDown={event=>keySelect(event,{kind:'cargo',id:c.cargo_id})}><rect x={-dimensions.palletWidth/(2*scale)} y={-dimensions.palletLength/(2*scale)} width={dimensions.palletWidth/scale} height={dimensions.palletLength/scale} rx=".06" fill="#d8a35f" stroke="#ffe6b0" strokeWidth=".04"/><text y=".06" textAnchor="middle" className="map-label cargo-text">{c.cargo_id}</text></g>})}
  {heatmap?.maxSeconds&&heatmap.cells.map(item=><rect key={`${item.cell[0]}:${item.cell[1]}`} className="heat-cell" x={item.cell[1]+.04} y={item.cell[0]+.04} width=".92" height=".92" fill="#f18648" fillOpacity={.1+.75*item.seconds/heatmap.maxSeconds!} pointerEvents="none"><title>{item.seconds.toFixed(2)} s</title></rect>)}
  {showReservations&&snapshot?.reservations?.map(item=><rect key={`${item.cell[0]}:${item.cell[1]}`} className="reservation-cell" x={item.cell[1]+.1} y={item.cell[0]+.1} width=".8" height=".8" fill="none" stroke="#f1d36d" strokeWidth=".08" strokeDasharray=".12 .08" pointerEvents="none"><title>{item.cargo}</title></rect>)}
  {showTraffic&&snapshot?.trafficReservations?.filter(item=>item.start<=snapshot.time+trafficOffset&&(item.end===null||snapshot.time+trafficOffset<item.end)).map((item,index)=><rect key={`${item.robot}:${item.cell[0]}:${item.cell[1]}:${index}`} className="traffic-cell" x={item.cell[1]+.19} y={item.cell[0]+.19} width=".62" height=".62" fill="#b596e8" fillOpacity=".5" stroke="#ddc9ff" strokeWidth=".06" pointerEvents="none"><title>{item.robot}</title></rect>)}
  {showPaths&&Object.entries(snapshot?.robots||{}).map(([id,robot])=>{const path=robot.trajectory;if(!path?.segments.length)return null;const points=[path.initial,...path.segments.map(segment=>segment.end)].map(position=>`${position[1]/scale},${position[0]/scale}`).join(' ');return <polyline key={id} points={points} fill="none" stroke="#75e4cd" strokeWidth=".08" opacity=".8" pointerEvents="none"/>})}
  {showRobots&&Object.entries(snapshot?.robots||{}).map(([id,robot])=>{const cargo=showCargo?snapshot?.carriers?.[id]:null;return <g key={id} ref={element=>{if(element)nodes.current.set(id,element);else nodes.current.delete(id)}} transform={`translate(${robot.position[1]/scale} ${robot.position[0]/scale})`} role="button" tabIndex={0} aria-label={`${lang==='zh'?'车辆':'Vehicle'} ${id}`} onClick={event=>{event.stopPropagation();onSelect({kind:'robot',id})}} onKeyDown={event=>keySelect(event,{kind:'robot',id})}>
   <rect x={-dimensions.robotWidth/(2*scale)} y={-dimensions.robotLength/(2*scale)} width={dimensions.robotWidth/scale} height={dimensions.robotLength/scale} rx=".09" fill={robot.state==='CHARGING'?'#f1bb67':'#7aaee1'} stroke="#d4f1ff" strokeWidth=".05"/>
   {cargo&&<rect x={-dimensions.palletWidth/(2*scale)} y={-dimensions.palletLength/(2*scale)} width={dimensions.palletWidth/scale} height={dimensions.palletLength/scale} rx=".05" fill="#d8a35f" stroke="#ffe6b0" strokeWidth=".04"/>}
   <text y=".07" textAnchor="middle" className="map-label robot-text">{id.replace('R-','')}</text>
  </g>})}
 </svg>;
}
