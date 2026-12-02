'use strict';
const canvas=document.querySelector('#scene'),ctx=canvas.getContext('2d');
let description='',visuals=[],latest=null;
const I=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
const vector=(s,fallback)=>s?s.trim().split(/\s+/).map(Number):fallback;
function multiply(a,b){return Array.from({length:16},(_,i)=>{const r=i%4,c=Math.floor(i/4);return [0,1,2,3].reduce((v,k)=>v+a[k*4+r]*b[c*4+k],0);});}
function origin(node){
 const [x,y,z]=vector(node?.getAttribute('xyz'),[0,0,0]),[r,p,w]=vector(node?.getAttribute('rpy'),[0,0,0]);
 const cr=Math.cos(r),sr=Math.sin(r),cp=Math.cos(p),sp=Math.sin(p),cw=Math.cos(w),sw=Math.sin(w);
 return [cw*cp,sw*cp,-sp,0,cw*sp*sr-sw*cr,sw*sp*sr+cw*cr,cp*sr,0,cw*sp*cr+sw*sr,sw*sp*cr-cw*sr,cp*cr,0,x,y,z,1];
}
function model(definitions){
 return definitions.map(def=>{
  const shape={localName:def.shape,getAttribute:key=>def.attributes[key]};
  let vertices=[],faces=[];
  if(shape.localName==='box'){
   const [x,y,z]=vector(shape.getAttribute('size'),[1,1,1]).map(v=>v/2);
   vertices=[[-x,-y,-z],[x,-y,-z],[x,y,-z],[-x,y,-z],[-x,-y,z],[x,-y,z],[x,y,z],[-x,y,z]];
   faces=[[0,3,2,1],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]];
  }else if(shape.localName==='cylinder'){
   const r=Number(shape.getAttribute('radius')),h=Number(shape.getAttribute('length'))/2,N=32;
   for(const z of [-h,h])for(let i=0;i<N;i++)vertices.push([r*Math.cos(i*2*Math.PI/N),r*Math.sin(i*2*Math.PI/N),z]);
   faces.push(Array.from({length:N},(_,i)=>i),Array.from({length:N},(_,i)=>i+N));
   for(let i=0;i<N;i++)faces.push([i,(i+1)%N,(i+1)%N+N,i+N]);
  }else return null;
  const rgba=vector(def.rgba,[.65,.72,.8,1]);
  return {name:def.name,vertices,faces,offset:origin({getAttribute:key=>def[key]}),color:rgba.slice(0,3).map(v=>Math.round(v*255)),alpha:shape.localName==='cylinder'?.25:.95};
 }).filter(Boolean);
}
function point(m,p){return [0,1,2].map(r=>m[r]*p[0]+m[4+r]*p[1]+m[8+r]*p[2]+m[12+r]);}
function draw(snapshot){
 ctx.fillStyle='#142131';ctx.fillRect(0,0,1280,720);
 const transforms=new Map((snapshot?.world?.transforms||[]).map(t=>[t.child_frame_id,t.matrix]));
 const isArm=(snapshot?.description||'').includes('name="rx200"');
 const phase=isArm?'RX-200 measured pose':snapshot?.fsm?.current_state||'waiting';
 ctx.fillStyle='#6ee1d1';ctx.font='14px system-ui';ctx.fillText('LIVE / WORLD TRANSFORMS',36,38);
 ctx.fillStyle='#edf3f8';ctx.font='bold 30px system-ui';ctx.fillText((isArm?'':'Choreography: ')+phase.replaceAll('_',' '),36,80);
 const views=[{x:440,y:420,s:1100,label:'ISOMETRIC',project:([x,y,z])=>[(x-y)*.707, (x+y)*.38-z*.92],depth:([x,y,z])=>x+y+z},
 {x:1040,y:245,s:510,label:'TOP · SIDE PUSHERS',project:([x,y,z])=>[-y,-x],depth:([x,y,z])=>z},
 {x:1040,y:535,s:650,label:'SIDE · LIFT + SLIDE',project:([x,y,z])=>[x,-z],depth:([x,y,z])=>-y}];
 if(isArm){views[0].s=700;views[1].label='TOP';views[2].label='SIDE';}
 for(const view of views){
  const project=p=>{const q=view.project(p);return [view.x+q[0]*view.s,view.y+q[1]*view.s];};
  ctx.strokeStyle='#293b4c';ctx.lineWidth=1;
  if(view===views[0])for(let i=-4;i<=4;i++)for(const swap of [false,true]){const a=project(swap?[i*.1,-.4,0]:[-.4,i*.1,0]),b=project(swap?[i*.1,.4,0]:[.4,i*.1,0]);ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();}
  const polygons=[];
  for(const visual of visuals){const world=transforms.get(visual.name);if(!world)continue;
   const matrix=multiply(world,visual.offset),vertices=visual.vertices.map(v=>point(matrix,v));
   for(const face of visual.faces){const points=face.map(i=>vertices[i]);polygons.push({points,depth:points.reduce((a,p)=>a+view.depth(p),0)/points.length,visual});}}
  polygons.sort((a,b)=>a.depth-b.depth);
  for(const {points,visual} of polygons){ctx.beginPath();points.forEach((p,i)=>{const q=project(p);i?ctx.lineTo(...q):ctx.moveTo(...q);});ctx.closePath();ctx.fillStyle=`rgba(${visual.color.join(',')},${visual.alpha})`;ctx.fill();ctx.strokeStyle=`rgba(${visual.color.join(',')},.7)`;ctx.stroke();}
  ctx.fillStyle='#aebdcc';ctx.font='12px system-ui';ctx.fillText(view.label,view===views[0]?36:870,view===views[0]?665:view===views[1]?130:440);
 }
 ctx.fillStyle='#aebdcc';ctx.font='14px system-ui';ctx.fillText(`${transforms.size} link frames · Z up · fixed base · no contact simulation`,36,697);
}
async function update(){
 try{const response=await fetch('/api/snapshot');if(!response.ok)throw Error('bridge unavailable');const snapshot=await response.json();
  if(snapshot.description&&snapshot.description!==description){visuals=model(snapshot.visuals||[]);description=snapshot.description;}
  latest=snapshot;draw(snapshot);
  document.querySelector('#connection').textContent=snapshot.connected&&snapshot.age<1?'Connected · runtime transforms at 10 Hz':'Waiting for runtime on port 9095';
 }catch(error){document.querySelector('#connection').textContent='Viewer bridge disconnected';}
 setTimeout(update,75);
}
// Same draw function is used for deterministic replay of recorded runtime snapshots.
window.robotViewer={draw,model,point,multiply,origin,get latest(){return latest;},setModel(definitions){visuals=model(definitions);}};
draw(null);update();
