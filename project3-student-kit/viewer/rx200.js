'use strict';
let rxState = null;
const rx = id => document.getElementById('rx-'+id);
async function rxAction(action, data={}) {
 try {
  const response = await fetch('/api/rx200/'+action, {method:'POST', headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});
  const result = await response.json();
  if (!response.ok) throw Error(result.error);
  rx('result').textContent = action==='command'?'Target queued; check measured feedback for execution.':'Request accepted.';
 } catch(e) { rx('result').textContent = e.message; }
}
rx('connect').addEventListener('submit', e => {
 e.preventDefault();
 rxAction('connect', {host:rx('host').value.trim(), port:Number(rx('port').value), namespace:rx('namespace').value.trim(), ros:Number(rx('ros').value), secure:rx('secure').checked});
});
rx('disconnect').onclick = () => rxAction('disconnect');
rx('arm').onclick = () => rxAction('arm', {enabled:true});
rx('disable').onclick = () => rxAction('arm', {enabled:false});
rx('copy').onclick = () => {
 for(const n of rxState?.joints||[]) if(Number.isFinite(rxState.positions[n])) document.getElementById('joint-'+n).value=rxState.positions[n].toFixed(4);
};
rx('send').onclick = () => {
 const duration = Number(rx('duration').value), sec=Math.floor(duration);
 rxAction('command', {joint_names:rxState.joints, points:[{positions:rxState.joints.map(n=>Number(document.getElementById('joint-'+n).value)),time_from_start:{sec,nanosec:Math.round((duration-sec)*1e9)}}]});
};
async function rxPoll() {
 try {
  const response = await fetch('/api/rx200');
  if(!response.ok) throw Error('RX200 adapter unavailable');
  rxState = await response.json();
  if(!rx('joints').children.length) for(const n of rxState.joints) {
   const label=document.createElement('label');label.textContent=n+' (rad) ';
   const input=document.createElement('input');input.id='joint-'+n;input.type='number';input.step='.01';input.value='0';
   [input.min,input.max]=rxState.limits[n];label.append(input);rx('joints').append(label);
  }
  const fresh=rxState.connected&&rxState.feedback_age!==null&&rxState.feedback_age<1;
  rx('arm').disabled=!fresh||rxState.armed;rx('send').disabled=!fresh||!rxState.armed;
  rx('status').textContent=(rxState.connected?'Connected':'Disconnected')+' · '+(fresh?'live feedback':'waiting for feedback')+' · commands '+(rxState.armed?'enabled':'disabled')+(rxState.error?' · '+rxState.error:'');
 } catch(e) {rx('status').textContent=e.message;rx('arm').disabled=rx('send').disabled=true;}
 setTimeout(rxPoll,250);
}
rxPoll();
