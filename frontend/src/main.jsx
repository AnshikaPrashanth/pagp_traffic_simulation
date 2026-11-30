import React, { useEffect, useMemo, useState } from 'react';
import { createRoot } from 'react-dom/client';
import { MapContainer, TileLayer, Polyline, CircleMarker, Popup, useMap } from 'react-leaflet';
import { LineChart, Line, Bar, ComposedChart, XAxis, YAxis, Tooltip, ResponsiveContainer, Legend } from 'recharts';
import 'leaflet/dist/leaflet.css';
import './style.css';

const API = '';
const cartoKey = import.meta.env.VITE_CARTO_KEY;
const tileUrl = cartoKey
  ? `https://basemaps.cartocdn.com/rastertiles/dark_all/{z}/{x}/{y}.png?key=${encodeURIComponent(cartoKey)}`
  : 'https://tile.openstreetmap.org/{z}/{x}/{y}.png';
const tileAttribution = cartoKey
  ? '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap contributors</a> &copy; CARTO'
  : '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap contributors</a>';
const scenarios = [
  ['BASELINE','Weekday baseline'],['PEAK_HOUR','Peak hour'],['ACCIDENT','Road closure'],
  ['EMERGENCY','Emergency response'],['ADAPTIVE_SIGNALS','Adaptive signals']
];
async function post(url, body = {}) {
  const response = await fetch(`${API}${url}`, { method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(body) });
  if (!response.ok) throw new Error((await response.json()).detail || response.statusText);
  return response.json();
}
function FitBounds({ edges }) {
  const map = useMap();
  useEffect(() => {
    const points = edges.flatMap(e => e.coords || []);
    if (!points.length) return;
    const frame = requestAnimationFrame(() => {
      map.invalidateSize();
      map.fitBounds(points, {padding:[40,40], maxZoom:17});
    });
    return () => cancelAnimationFrame(frame);
  }, [edges, map]);
  return null;
}
function App() {
  const [frame,setFrame] = useState(null), [network,setNetwork] = useState({edges:[]});
  const [connected,setConnected] = useState(false), [scenario,setScenario] = useState('BASELINE');
  const [error,setError] = useState(''), [compare,setCompare] = useState(null), [busy,setBusy] = useState(false);
  const [history,setHistory] = useState([]), [blocked,setBlocked] = useState(false);
  useEffect(() => { fetch('/api/network').then(r=>r.json()).then(setNetwork).catch(e=>setError(e.message)); }, []);
  useEffect(() => {
    let socket, retry, active = true;
    const connect = () => {
      const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
      socket = new WebSocket(`${protocol}//${location.host}/ws/simulation`);
      socket.onopen = () => setConnected(true);
      socket.onmessage = e => { const data=JSON.parse(e.data); setFrame(data); if (data.step % 5 === 0) setHistory(h=>[...h.slice(-59),{time:data.simulated_time,speed:data.avg_speed*3.6,wait:data.avg_wait}]); };
      socket.onclose = () => { setConnected(false); if(active) retry=setTimeout(connect,1500); };
    };
    connect(); return () => { active=false; clearTimeout(retry); socket?.close(); };
  },[]);
  const vehicles = frame?.vehicles || [];
  const run = async action => { try { setError(''); await post(`/api/simulation/${action}`); } catch(e) {setError(e.message);} };
  const configure = async body => { try { await post('/api/simulation/config',body); } catch(e) {setError(e.message);} };
  const selectScenario = async value => {setScenario(value);setCompare(null);try{await post('/api/scenarios/select',{scenario:value});}catch(e){setError(e.message);}};
  const toggleRoad = async () => {const next=!blocked; try {await post('/api/incident/block_road',{edge_id:1,blocked:next});setBlocked(next);}catch(e){setError(e.message);}};
  const dispatch = async () => {
    const nodes = network.nodes || [];
    if (nodes.length < 2) { setError('The loaded road network has no routeable node pair.'); return; }
    const adjacency = new Map(nodes.map(n=>[n.id,[]]));
    for (const edge of network.edges||[]) adjacency.get(edge.from_node)?.push(edge.to_node);
    let pair = null, best = -1;
    for (const start of nodes) {
      const distance = new Map([[start.id,0]]), queue=[start.id];
      for(let q=0;q<queue.length;q++) for(const next of adjacency.get(queue[q])||[]) {
        if(!distance.has(next)){distance.set(next,distance.get(queue[q])+1);queue.push(next);}
      }
      for(const dest of nodes) if(dest.id!==start.id && distance.has(dest.id)) {
        const d=Math.hypot(start.x-dest.x,start.y-dest.y)+distance.get(dest.id)*1000;
        if(d>best){best=d;pair=[start,dest];}
      }
    }
    if (!pair) { setError('The loaded directed road graph has no reachable node pair.'); return; }
    try { await post('/api/incident/emergency',{start_x:pair[0].x,start_y:pair[0].y,dest_x:pair[1].x,dest_y:pair[1].y}); }
    catch(e){setError(e.message);}
  };
  const runCompare = async () => {setBusy(true);try{setCompare(await post('/api/scenarios/compare',{scenario,steps:100}));}catch(e){setError(e.message);}finally{setBusy(false);}};
  // WebSocket edge telemetry carries live status only; keep geometry from /api/network.
  const allEdges = useMemo(()=>{
    const live = new Map((frame?.edges || []).map(edge => [edge.id, edge]));
    return (network.edges || []).map(edge => ({...edge, ...(live.get(edge.id) || {})}));
  },[frame,network]);
  const congestionColor = edge => {
    if (edge.is_blocked) return '#fb5368';
    const hue = 120 * (1 - Math.max(0,Math.min(100,edge.occupancy_pct||0))/100);
    return `hsl(${hue} 82% 48%)`;
  };
  return <main>
    <header><div><h1>Urban Traffic Simulation</h1><p><i className={connected?'online':''}/> {connected?'Live WebSocket stream':'Connecting…'} · Parallel traffic operations</p></div><div className="topstats"><span>Time <b>{frame?.simulated_time?.toFixed(1) ?? '0.0'} s</b></span><span>Vehicle updates/s <b>{frame?.vehicle_updates_per_second?.toLocaleString() ?? '—'}</b></span><span>Active vehicles <b>{frame?.active_vehicles ?? '—'}</b></span></div></header>
    {error && <div className="error" onClick={()=>setError('')}>{error} ×</div>}
    <section className="layout"><div className="mapbox"><MapContainer center={[40.758,-73.9855]} zoom={15} scrollWheelZoom><TileLayer attribution={tileAttribution} url={tileUrl} maxZoom={19}/><FitBounds edges={network.edges||[]}/>
      {allEdges.map(e=><Polyline key={e.id} positions={e.coords} pathOptions={{color:congestionColor(e),weight:Math.max(3,(e.lanes||1)*2),opacity:.82,dashArray:e.is_blocked?'7 7':undefined}}><Popup>{e.name} · {Number(e.occupancy_pct||0).toFixed(1)}% occupancy · {e.vehicle_count||0} vehicles · {e.speed_limit} m/s limit</Popup></Polyline>)}
      {(frame?.signals||network.signals||[]).map(s=><CircleMarker key={`s${s.node_id}`} center={[s.lat,s.lon]} radius={6} pathOptions={{color:'#e2e8f0',fillColor:s.phase?.includes('GREEN')?'#10b981':s.phase?.includes('YELLOW')?'#f59e0b':'#f43f5e',fillOpacity:1}}><Popup>{s.phase} · NS {s.queue_ns} / EW {s.queue_ew}<br/>Webster: {Number(s.webster_green_ns||0).toFixed(0)}s / {Number(s.webster_green_ew||0).toFixed(0)}s</Popup></CircleMarker>)}
      {vehicles.map(v=><CircleMarker key={v.id} center={[v.lat,v.lon]} radius={v.type==='EMERGENCY'?7:4} pathOptions={{color:'#fff',weight:1,fillColor:v.type==='EMERGENCY'?'#fb5368':v.type==='BUS'?'#fbbf24':v.type==='TRUCK'?'#c084fc':'#38bdf8',fillOpacity:.95}}><Popup>{v.type} · {v.speed} m/s</Popup></CircleMarker>)}
    </MapContainer><div className="legend">Cars · <b className="cyan">●</b> &nbsp; Bus · <b className="yellow">●</b> &nbsp; Emergency · <b className="red">●</b></div></div>
    <aside><section className="card"><h2>Simulation controls</h2><div className="buttonrow"><button onClick={()=>run(frame?.is_running?'pause':'start')}>{frame?.is_running?'Pause':'Start'}</button><button className="secondary" onClick={()=>run('reset')}>Reset</button></div><label>What-if scenario<select value={scenario} onChange={e=>selectScenario(e.target.value)}>{scenarios.map(([v,n])=><option key={v} value={v}>{n}</option>)}</select></label><div className="buttonrow"><button className="danger" onClick={toggleRoad}>{blocked?'Reopen road':'Close road segment'}</button><button className="amber" onClick={dispatch}>Dispatch EMS</button></div><label>Worker threads<select defaultValue="8" onChange={e=>configure({threads:+e.target.value})}>{[1,2,4,8,12,16].map(n=><option key={n}>{n}</option>)}</select></label><label>Signal control<select value={frame?.signal_mode||'ACTUATED_ADAPTIVE'} onChange={e=>configure({signal_mode:e.target.value})}><option value="FIXED_TIME">Fixed-time</option><option value="ACTUATED_ADAPTIVE">Webster actuated</option><option value="MAX_PRESSURE">Max pressure</option></select></label></section>
    <section className="card"><h2>Live telemetry</h2><div className="metrics"><div>Average speed<strong>{((frame?.avg_speed||0)*3.6).toFixed(1)} km/h</strong></div><div>Average wait<strong>{(frame?.avg_wait||0).toFixed(1)} s</strong></div><div>OpenMP threads<strong>{frame?.configured_threads ?? '—'}</strong></div><div>Load imbalance<strong>{(frame?.load_imbalance||0).toFixed(2)}</strong></div></div><div className="chart"><ResponsiveContainer><LineChart data={history}><XAxis dataKey="time" hide/><YAxis yAxisId="left" hide/><YAxis yAxisId="right" orientation="right" hide/><Tooltip contentStyle={{background:'#101b2b',border:'1px solid #29394c'}}/><Legend/><Line yAxisId="left" dataKey="speed" name="Speed km/h" stroke="#35bdd1" dot={false}/><Line yAxisId="right" dataKey="wait" name="Wait seconds" stroke="#f5b942" dot={false}/></LineChart></ResponsiveContainer></div><div className="cores">{(frame?.cpu_core_pct||[]).map((x,i)=><span key={i} title={`Host CPU core ${i+1}: ${Math.round(x)}%`} style={{height:`${Math.max(5,Math.min(100,x))}%`}}/> )}</div><small>Host CPU utilization by logical core (psutil)</small><div className="worker-load">{(frame?.worker_work_counts||[]).map((x,i)=><span key={i}>Thread {i}: {x} vehicle updates · {Number(frame?.worker_time_ms?.[i]||0).toFixed(2)} ms</span>)}</div><small>OpenMP work measured for the most recent engine step · {frame?.actual_worker_threads ?? 0} workers ran that step</small></section>
    <section className="card"><div className="titleline"><h2>Scenario decision support</h2><button className="small" disabled={busy} onClick={runCompare}>{busy?'Running?':'Compare'}</button></div>{compare?<><p>{compare.steps} engine steps ? {compare.scenario}</p><div className="compare">{compare.results.map(r=><div key={r.name}><b>{r.name}</b><span>Mean speed {Number(r.average_speed_mps).toFixed(2)} m/s</span><span>Mean wait {Number(r.average_wait_s).toFixed(2)} s</span><span>{r.completed_trips} completed trips</span></div>)}</div><div className="chart"><ResponsiveContainer><ComposedChart data={compare.results}><XAxis dataKey="name"/><YAxis yAxisId="speed"/><YAxis yAxisId="wait" orientation="right"/><Tooltip/><Legend/><Bar yAxisId="speed" dataKey="average_speed_mps" name="Mean speed (m/s)" fill="#35bdd1"/><Line yAxisId="wait" dataKey="average_wait_s" name="Mean wait (s)" stroke="#f5b942"/></ComposedChart></ResponsiveContainer></div></>:<p className="muted">Compare fixed-time and pressure-adaptive signal control on the selected demand scenario.</p>}</section></aside></section>
  </main>;
}
createRoot(document.getElementById('root')).render(<App/>);
