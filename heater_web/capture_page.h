const char CAPTURE_HTML[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta name="viewport" content="width=device-width,initial-scale=1"><title>CAN capture</title>
<style>
*{box-sizing:border-box}body{font:16px system-ui;background:#111827;color:#eee;max-width:1200px;margin:auto;padding:clamp(12px,3vw,24px)}
.card{background:#1f2937;padding:clamp(12px,3vw,20px);border-radius:12px;margin:12px 0}
.controls{display:flex;gap:8px;flex-wrap:wrap;align-items:center}button,select{font:inherit;padding:10px;min-height:44px;border-radius:6px;max-width:100%}
button{cursor:pointer}button:disabled{cursor:not-allowed;opacity:.5}a{color:#93c5fd}.warning{color:#fbbf24}.error{color:#fca5a5}
.viewport{height:min(60vh,500px);min-height:220px;overflow:auto;background:#111827}
table{border-collapse:collapse;min-width:860px;width:100%;font:13px ui-monospace,monospace}
th{position:sticky;top:0;background:#374151;text-align:left;z-index:1}th,td{height:32px;padding:4px 8px;white-space:nowrap;border-bottom:1px solid #374151}
tr.gap td{color:#fca5a5}tr.spacer td{padding:0;border:0}label{display:inline-flex;gap:6px;align-items:center}
</style></head><body><h1>CAN capture</h1>
<p>Records frames observed by the ESP32 and TX frames accepted by the MCP2515. TX accepted does not confirm delivery. Capture cannot guarantee a lossless bus trace.</p>
<div class="card"><div class="controls"><label for="storage">Store capture in</label>
<select id="storage"><option value="browser">Browser / PC</option><option value="device">ESP32 memory (2,048 frames)</option></select>
<button id="start" type="button" disabled>Start capture</button><button id="stop" type="button" disabled>Stop</button>
<button id="download" type="button" disabled>Download CSV</button><button id="clear" type="button" disabled>Clear</button></div>
<p>Browser mode requires this page to stay open and connected. The ESP32 holds a rolling 2,048-frame buffer; missed stream frames are reported. Device mode stops when its buffer fills. The ESP32 buffer is lost on reset; browser-held frames remain only while this page stays open.</p>
<p id="status" role="status">Connecting...</p><p id="warning" class="warning"></p><p id="message" class="error"></p>
<label><input id="follow" type="checkbox" checked> Follow newest frames</label></div>
<div class="card"><div class="viewport" id="viewport"><table><thead><tr><th>Seq</th><th>Elapsed ms</th><th>Direction</th><th>CAN ID</th><th>Type</th><th>DLC</th><th>Data</th><th>Interpretation</th></tr></thead><tbody id="rows"></tbody></table></div></div>
<p>Interpretations use the <a href="https://github.com/TrooperDuper/espar-airtronic-esphome/blob/main/docs/protocol-reference.md">original project's protocol research</a>; unknown and partial frames retain their raw data.</p>
<p><a href="/">Back to controls</a></p>
<script>
const rows=[],viewport=document.querySelector('#viewport'),tbody=document.querySelector('#rows');
let sessionId=0,cursor=0,frameCount=0,missed=0,info=null,busy=false,paused=false,connectionProblem=false,unit='F',generation=0;
const rowHeight=32,visibleExtra=12;
function hex(n,width){return n.toString(16).toUpperCase().padStart(width,'0')}
function temperature(c){return (unit==='C'?c:c*9/5+32).toFixed(1)+' '+unit}
function room(raw){return raw===0xFFFE||raw===0xFFFF?'unavailable':temperature(raw/10-50)}
function faultName(value){if(value===0)return 'none';const names=[];if(value&4)names.push('power-up lock');if(value&32)names.push('flame loss / fuel starvation');if(value&64)names.push('overtemperature / exhaust obstruction');if(value&0x9B)names.push('unknown bits');return names.join('; ')}
function decode(r){
  if((r.id&0xE0000000)!==0)return 'Unknown extended, remote, or error frame';
  const id=r.id&0x7FF,d=r.data.match(/../g)?.map(x=>parseInt(x,16))||[];
  if(id===0x2C4){
    if(d.length<3)return 'Heater status (incomplete)';
    const names={1:'Stopping',2:'Startup',3:'Idle',8:'Init',9:'Heating state',11:'Fault',33:'Fan'};
    const state=d[0]===3&&(d[1]&8)&&d[2]===0?'Cooldown':names[d[0]]||('state 0x'+hex(d[0],2));
    let text='Heater '+state+', substate 0x'+hex(d[1],2)+', fault 0x'+hex(d[2],2)+' ('+faultName(d[2])+')';
    if(d.length>=6)text+=', temperature '+room(d[4]|d[5]<<8)+(d[0]===9?' (controller value / echo)':' (heater status)');
    return text;
  }
  if(id===0x54){
    if(d.length<2)return 'Controller command (incomplete)';
    let text=d[0]===0&&d[1]===0?'OFF':d[0]===1&&d[1]===2?'Fan':d[0]===1&&d[1]===5?'Heat':'Unknown command';
    if(d[0]===1&&d[1]===5&&d.length>=6){const setpoint=d[2]|d[3]<<8;text+=', setpoint '+(setpoint>=0xFFFE?'unavailable':temperature(setpoint/10))+', room '+room(d[4]|d[5]<<8)}
    return text;
  }
  if(id===0x625)return d.length>=3?'Heater heartbeat, toggle 0x'+hex(d[1],2)+', session 0x'+hex(d[2],2):'Heater heartbeat';
  if(id===0x60D)return 'Controller heartbeat';
  if(id===0x2C5)return 'Heater reserved status';
  if(id===0x2C6)return 'Heater hardware configuration';
  if(id===0x55||id===0x56||id===0x57)return 'Controller configuration '+String.fromCharCode(65+id-0x55);
  if(id===0x65)return d.length>=3?'Controller status burst '+d[2]+', room '+room(d[0]|d[1]<<8):'Controller status burst';
  if(id===0x7A0)return d.length>=4&&d[0]===3&&d[1]===0x22?'Diagnostic read request 0x'+hex(d[2],2)+hex(d[3],2):'Diagnostic request / ISO-TP';
  if(id===0x73C)return 'Diagnostic response / ISO-TP';
  if([0x5C,0x5F,0x62,0x63,0x66,0x6D,0x10A,0x5D,0x5E,0x60,0x61,0x64,0x67,0x68,0x69,0x6A,0x6B,0x6C].includes(id))return 'Controller initialization / settings';
  return 'Unknown';
}
function type(r){return (r.id&0x20000000)?'Error':((r.id&0x80000000)?'Extended':'Standard')+((r.id&0x40000000)?' remote':'')}
function identifier(r){const extended=(r.id&0x80000000)!==0;return '0x'+hex((r.id&(extended?0x1FFFFFFF:0x7FF))>>>0,extended?8:3)}
function dataText(r){return (r.data.match(/../g)||[]).join(' ')}
function spacer(height){const tr=document.createElement('tr');tr.className='spacer';const td=document.createElement('td');td.colSpan=8;td.style.height=height+'px';tr.appendChild(td);return tr}
function render(){
  const start=Math.max(0,Math.floor(viewport.scrollTop/rowHeight)-visibleExtra);
  const end=Math.min(rows.length,start+Math.ceil(viewport.clientHeight/rowHeight)+2*visibleExtra);
  const fragment=document.createDocumentFragment();if(start)fragment.appendChild(spacer(start*rowHeight));
  for(let i=start;i<end;i++){const r=rows[i],tr=document.createElement('tr');
    if(r.gap){tr.className='gap';const td=document.createElement('td');td.colSpan=8;td.textContent='Missing '+r.gap+' stream frames starting at sequence '+r.seq;tr.appendChild(td)}
    else for(const value of [r.seq,r.time,r.tx?'TX queued':'RX',identifier(r),type(r),r.dlc,dataText(r),decode(r)]){const td=document.createElement('td');td.textContent=value;tr.appendChild(td)}
    fragment.appendChild(tr)}
  if(end<rows.length)fragment.appendChild(spacer((rows.length-end)*rowHeight));
  tbody.replaceChildren(fragment);
}
viewport.addEventListener('scroll',render);
function updateUi(){
  const active=info&&info.active,has=info&&info.id!==0;
  document.querySelector('#start').disabled=!info||!!has||busy||paused;
  document.querySelector('#stop').disabled=!active||busy||paused;
  document.querySelector('#clear').disabled=!has||active||info.checking||busy||paused;
  document.querySelector('#download').disabled=rows.length===0&&!has;
  document.querySelector('#storage').disabled=!!has||busy||paused;
  if(!info)return;
  if(has)document.querySelector('#storage').value=info.mode;
  const state=active?'Recording':info.checking?'Stopped; checking CAN errors':info.stop==='full'?'Stopped: ESP32 buffer full':info.stop==='counter_limit'?'Stopped: capture counter limit':has?'Stopped':'No capture';
  document.querySelector('#status').textContent=state+' | '+frameCount+' frames on this page | '+info.total+' observed by ESP32';
  const warnings=[];
  if(missed)warnings.push('Missing '+missed+' frames from the browser stream.');
  if(info.overflows)warnings.push(info.overflows+' MCP2515 receive-overflow indication(s); the number of lost bus frames is unknown.');
  if(info.stop==='full')warnings.push('Capture stopped at the ESP32 limit; later frames are not included.');
  if(info.stop==='counter_limit')warnings.push('Capture stopped at the sequence counter limit.');
  if(info.mode==='browser'&&active)warnings.push('Leaving or reloading this page discards browser-held frames.');
  if(!active&&cursor<info.total)warnings.push('Still loading captured frames; wait before downloading the complete available capture.');
  document.querySelector('#warning').textContent=warnings.join(' ');
}
async function poll(){
  if(paused)return;
  if(busy){setTimeout(poll,250);return}
  const started=generation;
  const controller=new AbortController(),timeout=setTimeout(()=>controller.abort(),3000);
  try{
    const requested=cursor,r=await fetch('/api/capture?from='+cursor,{cache:'no-store',signal:controller.signal});
    const s=await r.json();if(started!==generation)return;
    if(!r.ok){if(r.status===409&&sessionId!==0)paused=true;throw Error(s.message||'Capture request failed')}
    if(sessionId!==0&&s.id!==sessionId){paused=true;document.querySelector('#message').textContent='Capture changed elsewhere. Download this page before reloading.';updateUi();return}
    sessionId=s.id;info=s;unit=s.unit;
    if(s.first>requested){const gap=s.first-requested;rows.push({seq:requested,gap});missed+=gap;cursor=s.first}
    let sequence=cursor;
    for(const f of s.frames){rows.push({seq:sequence++,time:f[0],tx:f[1]!==0,id:f[2],dlc:f[3],data:f[4]});++frameCount}
    cursor=s.next;connectionProblem=false;document.querySelector('#message').textContent='';
    if(document.querySelector('#follow').checked&&s.frames.length){viewport.scrollTop=viewport.scrollHeight}
    render();if(document.querySelector('#follow').checked&&s.frames.length)viewport.scrollTop=viewport.scrollHeight;
    updateUi();
  }catch(e){if(started===generation){connectionProblem=true;document.querySelector('#message').textContent=paused?'Capture changed elsewhere. Download this page before reloading.':'Connection lost or capture unavailable; retrying. Browser-mode frames may be missed.'}}
  finally{clearTimeout(timeout);if(!paused)setTimeout(poll,info&&cursor<info.total?100:250)}
}
async function command(action,body){
  busy=true;++generation;updateUi();
  const controller=new AbortController(),timeout=setTimeout(()=>controller.abort(),3000);
  try{const r=await fetch('/api/capture/'+action,{method:'POST',body,signal:controller.signal});const s=await r.json();if(!r.ok)throw Error(s.message);
    document.querySelector('#message').textContent=s.message;
    if(action==='clear'){rows.length=0;sessionId=0;cursor=0;frameCount=0;missed=0;info=null;render()}
  }catch(e){document.querySelector('#message').textContent='Request failed: '+e.message+'. Check capture status before retrying.'}
  finally{clearTimeout(timeout);busy=false;updateUi()}
}
document.querySelector('#start').onclick=()=>command('start',new URLSearchParams({mode:document.querySelector('#storage').value}));
document.querySelector('#stop').onclick=()=>command('stop');
document.querySelector('#clear').onclick=()=>{if(confirm('Clear the capture from this page and the ESP32? Download it first if needed.'))command('clear')};
function csv(value){return '"'+String(value).replace(/"/g,'""')+'"'}
document.querySelector('#download').onclick=()=>{
  const state=paused?'session changed; incomplete':connectionProblem?'connection lost; incomplete':info?(info.active?'in progress':info.checking?'checking errors':cursor<info.total?'still loading':info.stop==='full'?'buffer full':info.stop==='counter_limit'?'counter limit':'stopped'):'unknown';
  const lines=['sequence,elapsed_ms,direction,can_id,type,dlc,data,interpretation,capture_mode,capture_state,stream_frames_missing,mcp_overflow_indications\r\n'];
  if(rows.length===0)lines.push(['','','','','','','','No frames observed',info?info.mode:'unknown',state,missed,info?info.overflows:'unknown'].map(csv).join(',')+'\r\n');
  for(const r of rows){const values=r.gap?[r.seq,'','','','','','','MISSING '+r.gap+' stream frames']: [r.seq,r.time,r.tx?'TX queued':'RX',identifier(r),type(r),r.dlc,dataText(r),decode(r)];
    values.push(info?info.mode:'unknown',state,missed,info?info.overflows:'unknown');lines.push(values.map(csv).join(',')+'\r\n')}
  const url=URL.createObjectURL(new Blob(lines,{type:'text/csv;charset=utf-8'})),a=document.createElement('a');a.href=url;a.download='can-capture.csv';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
window.addEventListener('beforeunload',e=>{if(info&&info.mode==='browser'&&rows.length){e.preventDefault();e.returnValue=''}});
poll();
</script></body></html>)HTML";
