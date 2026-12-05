import {Canvas, useFrame, useThree} from '@react-three/fiber';
import {Html, Line, OrbitControls} from '@react-three/drei';
import {Component,useEffect, useLayoutEffect, useMemo, useRef} from 'react';
import * as THREE from 'three';
import type {OrbitControls as OrbitControlsImpl} from 'three-stdlib';
import {trajectoryPosition} from './motion.mjs';
import {visualDimensions,type VisualDimensions} from './visualDimensions';
import type {Cargo,Cell,Heatmap,Robot,Snapshot,WarehouseMap} from './types';

export type Selection={kind:'robot'|'cargo';id:string};
export type ClockAnchor={snapshot:Snapshot;receivedAt:number};
type Props={map:WarehouseMap;config:Record<string,unknown>|undefined;snapshot:Snapshot|null;anchor:React.MutableRefObject<ClockAnchor|null>;view:'3d'|'2d';showCargo:boolean;showRobots:boolean;showPaths:boolean;showReservations:boolean;showTraffic:boolean;trafficOffset:number;heatmap:Heatmap|null;selected:Selection|null;follow:boolean;onSelect:(value:Selection|null)=>void;lang:'zh'|'en'};
const tileColors:Record<string,string>={A:'#274555',S:'#385562',I:'#347f91',O:'#b67a50',C:'#a68648',X:'#172938'};

class SceneBoundary extends Component<{children:React.ReactNode;fallback:React.ReactNode},{failed:boolean}> {
  state={failed:false};
  static getDerivedStateFromError(){return {failed:true};}
  render(){return this.state.failed?this.props.fallback:this.props.children;}
}

function Grid({map}:{map:WarehouseMap}) {
  const ref=useRef<THREE.InstancedMesh>(null);const size=map.cellSizeMeters;
  useLayoutEffect(()=>{
    const mesh=ref.current;if(!mesh)return;
    const temp=new THREE.Object3D();let index=0;
    for(let r=0;r<map.rows;r++) for(let c=0;c<map.cols;c++) {
      temp.position.set((c+.5-map.cols/2)*size,0,(r+.5-map.rows/2)*size);temp.updateMatrix();
      mesh.setMatrixAt(index,temp.matrix);mesh.setColorAt(index,new THREE.Color(tileColors[map.grid[r][c]]||tileColors.A));index++;
    }
    mesh.instanceMatrix.needsUpdate=true;if(mesh.instanceColor)mesh.instanceColor.needsUpdate=true;
  },[map,size]);
  return <instancedMesh ref={ref} args={[undefined,undefined,map.rows*map.cols]}>
    <boxGeometry args={[size*.96,size*.035,size*.96]}/><meshStandardMaterial roughness={.9}/>
  </instancedMesh>;
}
function Obstacles({map}:{map:WarehouseMap}) {
  const ref=useRef<THREE.InstancedMesh>(null);const size=map.cellSizeMeters;
  const cells=useMemo(()=>map.grid.flatMap((row,r)=>[...row].flatMap((kind,c)=>kind==='X'?[[r,c] as Cell]:[])),[map]);
  useLayoutEffect(()=>{const mesh=ref.current;if(!mesh)return;const object=new THREE.Object3D();cells.forEach(([r,c],i)=>{
    object.position.set((c+.5-map.cols/2)*size,size*.35,(r+.5-map.rows/2)*size);object.updateMatrix();mesh.setMatrixAt(i,object.matrix);
  });mesh.instanceMatrix.needsUpdate=true;},[cells,map,size]);
  if(!cells.length)return null;
  return <instancedMesh ref={ref} args={[undefined,undefined,cells.length]}><boxGeometry args={[size*.92,size*.7,size*.92]}/><meshStandardMaterial color="#213c4c" roughness={.9}/></instancedMesh>;
}
function Camera({map,view,snapshot,anchor,selected,follow}:{map:WarehouseMap;view:'3d'|'2d';snapshot:Snapshot|null;anchor:React.MutableRefObject<ClockAnchor|null>;selected:Selection|null;follow:boolean}) {
  const controls=useRef<OrbitControlsImpl>(null);const target=useMemo(()=>new THREE.Vector3(),[]);const delta=useMemo(()=>new THREE.Vector3(),[]);
  const {camera,size:viewport}=useThree();const extent=Math.max(map.rows,map.cols)*map.cellSizeMeters;
  const aspect=Math.max(.1,viewport.width/viewport.height);
  useEffect(()=>{
    if(view==='2d') {
      const visible=Math.max(map.rows,map.cols/aspect)*map.cellSizeMeters;
      camera.position.set(0,visible/(2*Math.tan(21*Math.PI/180))*1.28,.01);
    } else {
      const scale=Math.max(1,1/aspect);
      camera.position.set(extent*.95*scale,extent*1.25*scale,extent*.95*scale);
    }
    camera.near=.1;camera.far=extent*10+100;camera.lookAt(0,0,0);camera.updateProjectionMatrix();
  },[camera,extent,view,aspect,map]);
  useFrame(()=>{const control=controls.current;const robot=selected?.kind==='robot'?snapshot?.robots[selected.id]:null;if(!control||!follow||!robot)return;
    const position=robot.trajectory?trajectoryPosition(robot.trajectory,displayTime(anchor.current)):robot.position;
    const [x,z]=worldPosition(position,map);target.set(x,0,z);delta.copy(target).sub(control.target);control.target.copy(target);camera.position.add(delta);control.update();});
  return <OrbitControls ref={controls} makeDefault enableRotate={view==='3d'} maxPolarAngle={Math.PI/2.04} minDistance={2} maxDistance={extent*4+20}/>;
}
export function displayTime(anchor:ClockAnchor|null):number {
  if(!anchor)return 0;
  const s=anchor.snapshot;
  if(s.engineStatus!=='RUNNING'||s.playback?.mode!=='REALTIME'||!s.playback.speed||s.nextEventTime==null)return s.time;
  return Math.max(s.time,Math.min(s.nextEventTime,s.time+(performance.now()-anchor.receivedAt)/1000*s.playback.speed));
}
function worldPosition(position:Cell,map:WarehouseMap):[number,number] {
  const size=map.cellSizeMeters;return [position[1]-map.cols*size/2,position[0]-map.rows*size/2];
}
function Pallet({id,carried,onSelect,lang,dimensions:d}:{id:string;carried:boolean;onSelect:()=>void;lang:'zh'|'en';dimensions:VisualDimensions}) {
  const deck=Math.min(.07,Math.max(0,d.cargoHeight-d.palletClearance));const cargo=Math.max(0,d.cargoHeight-d.palletClearance-deck);
  return <group position={[0,carried ? d.liftHeight : 0,0]} onClick={(event)=>{event.stopPropagation();onSelect()}}>
    <mesh position={[-d.palletWidth*.32,d.palletClearance/2,0]}><boxGeometry args={[d.palletWidth*.15,d.palletClearance,d.palletLength*.94]}/><meshStandardMaterial color="#9c7b54"/></mesh>
    <mesh position={[d.palletWidth*.32,d.palletClearance/2,0]}><boxGeometry args={[d.palletWidth*.15,d.palletClearance,d.palletLength*.94]}/><meshStandardMaterial color="#9c7b54"/></mesh>
    {deck>0&&<mesh position={[0,d.palletClearance+deck/2,0]}><boxGeometry args={[d.palletWidth,deck,d.palletLength]}/><meshStandardMaterial color="#c5a272"/></mesh>}
    {cargo>0&&<mesh position={[0,d.palletClearance+deck+cargo/2,0]}><boxGeometry args={[d.palletWidth*.85,cargo,d.palletLength*.85]}/><meshStandardMaterial color="#d8a35f" roughness={.95}/></mesh>}
    <Html style={{pointerEvents:'none'}} center position={[0,d.cargoHeight+.1,0]} distanceFactor={8}><span className="scene-label cargo-label" style={{pointerEvents:'auto',cursor:'pointer'}} role="button" tabIndex={0} aria-label={`${lang==='zh'?'货物':'Cargo'} ${id}`} onClick={event=>{event.stopPropagation();onSelect()}} onKeyDown={event=>{if(event.key==='Enter'||event.key===' '){event.preventDefault();event.stopPropagation();onSelect()}}}>{id}</span></Html>
  </group>;
}
function RobotModel({id,robot,cargo,map,anchor,onSelect,onCargo,lang,dimensions:d}:{id:string;robot:Robot;cargo:string|null;map:WarehouseMap;anchor:React.MutableRefObject<ClockAnchor|null>;onSelect:()=>void;onCargo:(id:string)=>void;dimensions:VisualDimensions;lang:'zh'|'en'}) {
  const group=useRef<THREE.Group>(null);
  useFrame(()=>{
    if(!group.current)return;
    const position=robot.trajectory ? trajectoryPosition(robot.trajectory,displayTime(anchor.current)) : robot.position;
    const [x,z]=worldPosition(position,map);group.current.position.set(x,0,z);
  });
  const [x,z]=worldPosition(robot.position,map);
  const color=robot.state==='CHARGING'?'#f1bb67':robot.state.includes('LOADED')?'#66d2bb':'#7aaee1';
  return <group ref={group} position={[x,0,z]}>
    <group onClick={(event)=>{event.stopPropagation();onSelect()}}>
      <mesh position={[0,d.robotHeight/2,0]}><boxGeometry args={[d.robotWidth,d.robotHeight,d.robotLength]}/><meshStandardMaterial color={color} metalness={.38} roughness={.45}/></mesh>
      <mesh position={[0,d.robotHeight*.9,0]}><boxGeometry args={[d.robotWidth*.68,d.robotHeight*.16,d.robotLength*.68]}/><meshStandardMaterial color="#263c4e"/></mesh>
      <mesh position={[d.robotWidth*.32,d.robotHeight,d.robotLength*.32]}><sphereGeometry args={[Math.min(d.robotWidth,d.robotLength)*.05,8,8]}/><meshBasicMaterial color="#d6fff3"/></mesh>
      <Html style={{pointerEvents:'none'}} center position={[0,d.robotHeight+.18,0]} distanceFactor={8}><span className="scene-label robot-label" style={{pointerEvents:'auto',cursor:'pointer'}} role="button" tabIndex={0} aria-label={`${lang==='zh'?'车辆':'Vehicle'} ${id}`} onClick={event=>{event.stopPropagation();onSelect()}} onKeyDown={event=>{if(event.key==='Enter'||event.key===' '){event.preventDefault();event.stopPropagation();onSelect()}}}>{id.replace('R-','')}</span></Html>
    </group>
    {cargo&&<Pallet id={cargo} carried onSelect={()=>onCargo(cargo)} lang={lang} dimensions={d}/>}
  </group>;
}
function FixedCargo({cargo,map,onSelect,lang,dimensions}:{cargo:Cargo;map:WarehouseMap;onSelect:()=>void;lang:'zh'|'en';dimensions:VisualDimensions}) {
  let cell=cargo.cell;
  if(!cell && (cargo.state==='AT_INBOUND'||cargo.state==='AT_OUTBOUND')) {
    const id=cargo.state==='AT_INBOUND'?cargo.inbound_port:cargo.outbound_port;
    const facility=map.facilities.find(item=>item.id===id);if(facility)cell=[facility.row,facility.col];
  }
  if(!cell)return null;
  const size=map.cellSizeMeters;const [x,z]=worldPosition([(cell[0]+.5)*size,(cell[1]+.5)*size],map);
  return <group position={[x,0,z]}><Pallet id={cargo.cargo_id} carried={false} onSelect={onSelect} lang={lang} dimensions={dimensions}/></group>;
}
export function WarehouseScene({map,config,snapshot,anchor,view,showCargo,showRobots,showPaths,showReservations,showTraffic,trafficOffset,heatmap,selected,follow,onSelect,lang}:Props) {
  const dimensions=visualDimensions(config);
  const fixed=useMemo(()=>Object.values(snapshot?.cargo||{}).filter(c=>['STORED','AT_INBOUND','AT_OUTBOUND'].includes(c.state)),[snapshot]);
  const extent=Math.max(map.rows,map.cols)*map.cellSizeMeters;
  const fallback=<div className="empty-scene">{lang==='zh'?'当前浏览器不支持三维，请切换俯视图。':'3D is unavailable in this browser; switch to top view.'}</div>;
  return <SceneBoundary fallback={fallback}><Canvas fallback={fallback} camera={{position:[extent*.95,extent*1.25,extent*.95],fov:42,near:.1,far:extent*10+100}} onPointerMissed={()=>onSelect(null)} dpr={[1,1.5]}>
    <color attach="background" args={['#0c1e2b']}/><ambientLight intensity={1.5}/><directionalLight position={[10,24,12]} intensity={2}/>
    <Grid map={map}/><Obstacles map={map}/><Camera map={map} view={view} snapshot={snapshot} anchor={anchor} selected={selected} follow={follow}/>
    {map.facilities.map(f=>{const size=map.cellSizeMeters;const [x,z]=worldPosition([(f.row+.5)*size,(f.col+.5)*size],map);return <group key={f.id} position={[x,.05,z]}>
      <mesh position={[0,.08,0]}><boxGeometry args={[size*.66,.16,size*.66]}/><meshStandardMaterial color={f.type==='INBOUND'?'#57b4c9':f.type==='OUTBOUND'?'#e2a072':'#e2bc6c'}/></mesh>
      <Html style={{pointerEvents:'none'}} center position={[0,.35,0]} distanceFactor={10}><span className="scene-label facility-label">{f.id}</span></Html>
    </group>})}
    {showCargo&&fixed.map(c=><FixedCargo key={c.cargo_id} cargo={c} map={map} onSelect={()=>onSelect({kind:'cargo',id:c.cargo_id})} lang={lang} dimensions={dimensions}/>)}
    {heatmap?.maxSeconds&&heatmap.cells.map(item=>{const size=map.cellSizeMeters;const [x,z]=worldPosition([(item.cell[0]+.5)*size,(item.cell[1]+.5)*size],map);return <mesh key={`${item.cell[0]}:${item.cell[1]}`} position={[x,.015,z]} rotation={[-Math.PI/2,0,0]}><planeGeometry args={[size*.92,size*.92]}/><meshBasicMaterial color="#f18648" transparent opacity={.1+.75*item.seconds/heatmap.maxSeconds!} depthWrite={false}/></mesh>})}
    {showReservations&&snapshot?.reservations?.map(item=>{const size=map.cellSizeMeters;const [x,z]=worldPosition([(item.cell[0]+.5)*size,(item.cell[1]+.5)*size],map);return <mesh key={`${item.cell[0]}:${item.cell[1]}`} position={[x,.025,z]} rotation={[-Math.PI/2,0,0]}><planeGeometry args={[size*.8,size*.8]}/><meshBasicMaterial color="#f1d36d" transparent opacity={.45} depthWrite={false}/></mesh>})}
    {showTraffic&&snapshot?.trafficReservations?.filter(item=>item.start<=snapshot.time+trafficOffset&&(item.end===null||snapshot.time+trafficOffset<item.end)).map((item,index)=>{const size=map.cellSizeMeters;const [x,z]=worldPosition([(item.cell[0]+.5)*size,(item.cell[1]+.5)*size],map);return <mesh key={`${item.robot}:${item.cell[0]}:${item.cell[1]}:${index}`} position={[x,.045,z]} rotation={[-Math.PI/2,0,0]}><planeGeometry args={[size*.62,size*.62]}/><meshBasicMaterial color="#b596e8" transparent opacity={.5} depthWrite={false}/></mesh>})}
    {showPaths&&Object.entries(snapshot?.robots||{}).map(([id,robot])=>{const path=robot.trajectory;if(!path?.segments.length)return null;
      const points:[number,number,number][]=[path.initial,...path.segments.map(segment=>segment.end)].map(position=>{const [x,z]=worldPosition(position,map);return [x,.07,z]});
      return <Line key={id} points={points} color="#75e4cd" lineWidth={2} transparent opacity={.8}/>;})}
    {showRobots&&Object.entries(snapshot?.robots||{}).map(([id,robot])=><RobotModel key={id} id={id} robot={robot} map={map} anchor={anchor}
      cargo={showCargo ? snapshot?.carriers?.[id]||null : null} onSelect={()=>onSelect({kind:'robot',id})} onCargo={cargo=>onSelect({kind:'cargo',id:cargo})} lang={lang} dimensions={dimensions}/>)}
  </Canvas></SceneBoundary>;
}
