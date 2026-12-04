import {useCallback,useEffect,useRef,useState} from 'react';

type Item={index:number;time:number;kind:string;entity:string|null;detail?:{kind:string;payload:Record<string,unknown>}};
type Page={events:Item[];nextAfter:number;hasMore:boolean};
type Props={runId:string;lang:'zh'|'en';canSeek:boolean;onSeek:(time:number)=>void};
export function EventsPanel({runId,lang,canSeek,onSeek}:Props){
 const zh=lang==='zh';const [items,setItems]=useState<Item[]>([]);const [after,setAfter]=useState(-1);const [more,setMore]=useState(true);const [query,setQuery]=useState('');const [error,setError]=useState('');const [busy,setBusy]=useState(false);const generation=useRef(0);
 const load=useCallback(async(cursor:number,version:number)=>{setBusy(true);setError('');try{
  const response=await fetch(`/api/runs/${encodeURIComponent(runId)}/events?after=${cursor}&limit=20`);const body=await response.json();if(!response.ok)throw new Error(body.message||`HTTP ${response.status}`);
  if(generation.current!==version)return;const page=body as Page;setItems(old=>cursor===-1?page.events:[...old,...page.events]);setAfter(page.nextAfter);setMore(page.hasMore);
 }catch(e){if(generation.current===version)setError(e instanceof Error?e.message:String(e));}finally{if(generation.current===version)setBusy(false);}},[runId]);
 useEffect(()=>{const version=++generation.current;setItems([]);setAfter(-1);setMore(true);setQuery('');void load(-1,version);return()=>{generation.current++}},[load]);
 const match=query.trim().toLowerCase();const visible=items.filter(item=>!match||JSON.stringify(item).toLowerCase().includes(match));
 return <section className="panel events-panel"><div className="panel-title"><div><span className="section-kicker">EVENT JOURNAL</span><h2>{zh?'运行事件':'Run events'}</h2></div><span className="section-number">03</span></div>
  <div className="events-tools"><input aria-label={zh?'筛选已加载事件':'Filter loaded events'} placeholder={zh?'筛选类型、车辆或货物':'Filter type, vehicle or cargo'} value={query} onChange={e=>setQuery(e.target.value)}/><span>{zh?`已加载 ${items.length} 条`:`${items.length} loaded`}</span></div>
  {error&&<p className="events-error" role="alert">{error}</p>}
  <div className="events-list">{visible.map(item=><button key={item.index} className="event-item" disabled={!canSeek} onClick={()=>onSeek(item.time)} title={canSeek?(zh?'跳转到事件时间':'Seek to event time'):undefined}>
   <span><b>{item.detail?.kind||item.kind}</b><small>#{item.index} · {item.time.toFixed(2)} s{item.entity?` · ${item.entity}`:''}</small></span>{item.detail&&<code>{JSON.stringify(item.detail.payload)}</code>}
  </button>)}{!busy&&!visible.length&&<p className="empty-detail">{items.length?(zh?'已加载事件中没有匹配项。':'No matches among loaded events.'):(zh?'没有已记录事件。':'No recorded events.')}</p>}</div>
  {more&&<div className="events-footer"><button className="outlined" disabled={busy} onClick={()=>void load(after,generation.current)}>{busy?(zh?'加载中…':'Loading…'):(zh?'加载更多':'Load more')}</button></div>}
 </section>;
}
