/* Capture real runtime snapshots, render with the exact viewer/app.js renderer.
   Requires @napi-rs/canvas in NODE_PATH and ffmpeg. Start make demo + make viewer. */
const {createCanvas}=require('@napi-rs/canvas');
const fs=require('fs'),path=require('path'),os=require('os'),vm=require('vm'),{execFileSync}=require('child_process');
(async()=>{
 const out=path.resolve(__dirname,'../viewer/assets'),tmp=fs.mkdtempSync(path.join(os.tmpdir(),'cleaner-video-'));
 const canvas=createCanvas(1280,720),label={textContent:''};
 const context={document:{querySelector:s=>s==='#scene'?canvas:label},window:{},fetch:()=>Promise.reject(Error('manual capture')),setTimeout:()=>{}};
 vm.createContext(context);vm.runInContext(fs.readFileSync(path.resolve(__dirname,'../viewer/app.js'),'utf8'),context);
 const renderer=context.window.robotViewer,seen=new Set(),samples=[],positions={};
 const begin=Date.now();
 for(let i=0;i<160;i++){
  await new Promise(r=>setTimeout(r,Math.max(0,begin+i*100-Date.now())));
  const s=await (await fetch('http://127.0.0.1:8001/api/snapshot')).json();
  if(!s.connected||s.age>1||s.world?.transforms.length!==12)throw Error('live cleaner unavailable');
  renderer.setModel(s.visuals);renderer.draw(s);seen.add(s.fsm.current_state);
  samples.push({time:(Date.now()-begin)/1000,world:s.world,fsm:s.fsm});
  for(const t of s.world.transforms)(positions[t.child_frame_id]??=[]).push(t.matrix.slice(12,15));
  fs.writeFileSync(path.join(tmp,`frame-${String(i).padStart(4,'0')}.png`),canvas.toBuffer('image/png'));
  if(i===80)fs.writeFileSync(path.join(out,'demo-poster.png'),canvas.toBuffer('image/png'));
 }
 for(const state of ['home','push','retract','lift','slide','slide_back'])if(!seen.has(state))throw Error('Missing state '+state);
 for(const [link,axis,min] of [['left_arm_link',1,.08],['right_arm_link',1,.08],['left_support_foot',2,.035],['right_support_foot',0,.06]]){
  const values=positions[link].map(p=>p[axis]);if(Math.max(...values)-Math.min(...values)<min)throw Error('Insufficient movement '+link);
 }
 const m=renderer.origin({getAttribute:key=>key==='xyz'?'1 2 3':'0 0 0'});
 if(JSON.stringify(renderer.point(renderer.multiply(m,m),[0,0,0]))!=='[2,4,6]')throw Error('matrix convention failed');
 fs.writeFileSync(path.join(out,'capture.json'),JSON.stringify({source:'Live /xform_world and /fsm/status; same canvas renderer as browser',samples}));
 execFileSync('ffmpeg',['-y','-framerate','10','-i',path.join(tmp,'frame-%04d.png'),'-c:v','libx264','-pix_fmt','yuv420p','-movflags','+faststart',path.join(out,'cleaner-demo.mp4')],{stdio:'pipe'});
 console.log(JSON.stringify({states:[...seen],frames:samples.length,elapsed:samples.at(-1).time,output:path.join(out,'cleaner-demo.mp4')},null,2));
})().catch(e=>{console.error(e);process.exit(1);});
