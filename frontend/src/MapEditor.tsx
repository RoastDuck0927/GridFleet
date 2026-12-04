import {useRef,useState} from 'react';
import type {Facility,WarehouseMap} from './types';

type Props={map:WarehouseMap;lang:'zh'|'en';onCancel:()=>void;onSave:(map:WarehouseMap)=>void};
type Cell=[number,number];
type Mode='cell'|'row'|'column'|'box';
const names:Record<string,Facility['type']>={I:'INBOUND',O:'OUTBOUND',C:'CHARGING'};
const colors:Record<string,string>={A:'#274555',S:'#527180',X:'#172938',I:'#57b4c9',O:'#e2a072',C:'#e2bc6c'};
export function MapEditor({map,lang,onCancel,onSave}:Props){
 const zh=lang==='zh';const [draft,setDraft]=useState<WarehouseMap>(()=>structuredClone(map));
 const [rows,setRows]=useState(map.rows);const [cols,setCols]=useState(map.cols);const [size,setSize]=useState(map.cellSizeMeters);
 const [mode,setMode]=useState<Mode>('cell');const [kind,setKind]=useState('S');const [error,setError]=useState('');const [message,setMessage]=useState('');const [busy,setBusy]=useState(false);
 const start=useRef<Cell|null>(null);const svg=useRef<SVGSVGElement>(null);
 function resize(blank:boolean){
  if(!Number.isSafeInteger(rows)||!Number.isSafeInteger(cols)||rows<1||cols<1||!Number.isFinite(size)||size<=0){setError(zh?'请输入有效的正整数行列和正数格长。':'Enter positive integer dimensions and a positive cell size.');return;}
  const grid=Array.from({length:rows},(_,r)=>Array.from({length:cols},(_,c)=>blank?'A':draft.grid[r]?.[c]||'A').join(''));
  setDraft({...draft,rows,cols,cellSizeMeters:size,grid,facilities:blank?[]:draft.facilities.filter(f=>f.row<rows&&f.col<cols)});setError('');setMessage('');
 }
 function cell(event:React.PointerEvent):Cell|null{
  const element=svg.current;const matrix=element?.getScreenCTM();if(!element||!matrix)return null;
  const p=new DOMPoint(event.clientX,event.clientY).matrixTransform(matrix.inverse());const r=Math.floor(p.y),c=Math.floor(p.x);
  return r>=0&&r<draft.rows&&c>=0&&c<draft.cols?[r,c]:null;
 }
 function paint(first:Cell,last:Cell){
  let r0=first[0],r1=first[0],c0=first[1],c1=first[1];
  if(mode==='row'){c0=0;c1=draft.cols-1;}else if(mode==='column'){r0=0;r1=draft.rows-1;}else if(mode==='box'){r0=Math.min(first[0],last[0]);r1=Math.max(first[0],last[0]);c0=Math.min(first[1],last[1]);c1=Math.max(first[1],last[1]);}
  const grid=draft.grid.map(row=>[...row]);const facilities=draft.facilities.filter(f=>f.row<r0||f.row>r1||f.col<c0||f.col>c1);const ids=new Set(facilities.map(f=>f.id));
  for(let r=r0;r<=r1;r++)for(let c=c0;c<=c1;c++){
   grid[r][c]=kind;if(names[kind]){const old=draft.facilities.find(f=>f.row===r&&f.col===c&&f.type===names[kind]);let id=old?.id||`${kind}-${r+1}-${c+1}`;let n=2;while(ids.has(id))id=`${kind}-${r+1}-${c+1}-${n++}`;ids.add(id);facilities.push({id,row:r,col:c,type:names[kind]});}
  }
  setDraft({...draft,grid:grid.map(row=>row.join('')),facilities});setError('');setMessage('');
 }
 async function validate(save:boolean){setBusy(true);setError('');setMessage('');try{
  const response=await fetch('/api/maps/validate',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(draft)});
  const body=await response.json();if(!response.ok)throw new Error(body.message||`HTTP ${response.status}`);
  if(save)onSave(draft);else setMessage(zh?'地图校验通过。':'Map validated.');
 }catch(e){setError(e instanceof Error?e.message:String(e));}finally{setBusy(false);}}
 function download(){const url=URL.createObjectURL(new Blob([JSON.stringify(draft,null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download='gridfleet-map.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
 return <div className="editor-backdrop"><section className="editor panel" role="dialog" aria-modal="true" aria-labelledby="editor-title">
  <div className="stage-head"><div><span className="section-kicker">MAP EDITOR</span><h2 id="editor-title">{zh?'地图编辑':'Map editor'}</h2></div><button className="outlined" onClick={onCancel}>{zh?'取消':'Cancel'}</button></div>
  <div className="editor-body"><div className="editor-settings"><div className="number-grid"><label>{zh?'行':'Rows'}<input aria-label={zh?'行数':'Rows'} type="number" min="1" value={rows} onChange={e=>setRows(Number(e.target.value))}/></label><label>{zh?'列':'Columns'}<input aria-label={zh?'列数':'Columns'} type="number" min="1" value={cols} onChange={e=>setCols(Number(e.target.value))}/></label><label>{zh?'格长（米）':'Cell size (m)'}<input aria-label={zh?'格长':'Cell size'} type="number" min="0.01" step="0.1" value={size} onChange={e=>setSize(Number(e.target.value))}/></label></div>
  <div className="editor-actions"><button className="outlined" onClick={()=>resize(false)}>{zh?'调整尺寸':'Resize'}</button><button className="outlined" onClick={()=>resize(true)}>{zh?'新建空地图':'New blank map'}</button></div>
  <label className="editor-label">{zh?'编辑范围':'Selection'}<select aria-label={zh?'编辑范围':'Selection'} value={mode} onChange={e=>setMode(e.target.value as Mode)}><option value="cell">{zh?'单格':'Cell'}</option><option value="row">{zh?'整行':'Row'}</option><option value="column">{zh?'整列':'Column'}</option><option value="box">{zh?'框选':'Rectangle'}</option></select></label>
  <label className="editor-label">{zh?'格子类型':'Cell type'}<select aria-label={zh?'格子类型':'Cell type'} value={kind} onChange={e=>setKind(e.target.value)}><option value="S">{zh?'货位':'Storage'}</option><option value="A">{zh?'通道':'Aisle'}</option><option value="X">{zh?'障碍':'Blocked'}</option><option value="I">{zh?'入库口':'Inbound'}</option><option value="O">{zh?'出库口':'Outbound'}</option><option value="C">{zh?'充电口':'Charging'}</option></select></label>
  <p className="hint">{zh?'单击编辑；框选时按住并拖动。设施名称可在下方修改。':'Click to paint; drag for rectangle selection. Rename facilities below.'}</p>
  <div className="facility-list">{draft.facilities.map((f,i)=><label key={`${f.row}:${f.col}`}>{f.type} · {f.row},{f.col}<input aria-label={`${zh?'设施名称':'Facility name'} ${f.row},${f.col}`} value={f.id} onChange={e=>{const facilities=draft.facilities.slice();facilities[i]={...f,id:e.target.value};setDraft({...draft,facilities});setMessage('');}}/></label>)}</div></div>
  <div className="editor-canvas"><svg ref={svg} viewBox={`0 0 ${draft.cols} ${draft.rows}`} aria-label={zh?'地图编辑网格':'Map editing grid'} onPointerDown={e=>{const selected=cell(e);if(selected){start.current=selected;e.currentTarget.setPointerCapture(e.pointerId)}}} onPointerUp={e=>{const first=start.current;const last=cell(e);start.current=null;if(first&&last)paint(first,last);if(e.currentTarget.hasPointerCapture(e.pointerId))e.currentTarget.releasePointerCapture(e.pointerId)}} onPointerCancel={()=>{start.current=null}}>
   {draft.grid.flatMap((row,r)=>[...row].map((type,c)=><rect key={`${r}:${c}`} x={c+.025} y={r+.025} width=".95" height=".95" fill={colors[type]}><title>{r},{c}: {type}</title></rect>))}
   {draft.facilities.map(f=><text key={`${f.row}:${f.col}`} x={f.col+.5} y={f.row+.6} textAnchor="middle" className="map-label facility-text">{f.id}</text>)}
  </svg></div></div>
  {(error||message)&&<div className={`notice ${error?'error':''}`} role="status">{error||message}</div>}
  <div className="editor-footer"><button className="outlined" onClick={download}>{zh?'导出 JSON':'Export JSON'}</button><button className="outlined" disabled={busy} onClick={()=>void validate(false)}>{zh?'校验地图':'Validate'}</button><button className="primary" disabled={busy} onClick={()=>void validate(true)}>{zh?'保存地图':'Use map'}</button></div>
 </section></div>;
}
