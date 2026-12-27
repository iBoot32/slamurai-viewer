// Measures old against new smoothing on the recorded drive, with a made-up network delay:  node replay/ab.js
const P=require('../web/js/predict.js'), rec=require('./replay.json');
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a)), clamp=(v,a,b)=>Math.max(a,Math.min(b,v)), ease=(dt,tau)=>1-Math.exp(-dt/tau);
const poses=rec.filter(([,m])=>m.k==='state'&&m.pose).map(([t,m])=>[t,...m.pose]);
const truth=t=>{ let i=1; while(i<poses.length-1&&poses[i][0]<t) i++; const a=poses[i-1], b=poses[i], k=clamp((t-a[0])/(b[0]-a[0]||1),0,1); return [a[1]+(b[1]-a[1])*k,a[2]+(b[2]-a[2])*k]; };
let seed=1; const rnd=()=>(seed=(seed*16807)%2147483647)/2147483647;
for(const [name,base,jit,spike] of [['good Wi-Fi',.02,.02,0],['usual Wi-Fi',.03,.09,.02],['bad Wi-Fi',.05,.18,.05]]){
  seed=1; let last=0; const got=poses.map(p=>{ last=Math.max(last+.001,p[0]+base+rnd()*jit+(rnd()<spike?.3:0)); return [last,p]; });
  for(const kind of ['old','new']){
    const trail=[], s=P.predictor(); let i=0, me=null, prev=null, v=null, jumps=0, acc=0, err=0, n=0; const dt=1/60;
    for(let t=got[0][0];t<got[got.length-1][0];t+=dt){
      while(i<got.length&&got[i][0]<=t){ const [at,p]=got[i++]; trail.push([at,p[1],p[2],p[3]]); if(trail.length>12) trail.shift(); P.predictFix(s,p.slice(1),at,p[0]); }
      if(kind==='old'){ let j=trail.length-1; while(j>0&&trail[j-1][0]>t-.13) j--; const b=trail[j], a=trail[j-1]; let q=b.slice(1); if(a&&b[0]>t-.13){ const k=clamp((t-.13-a[0])/Math.max(b[0]-a[0],.001),0,1); q=[0,1,2].map(c=>a[c+1]+(b[c+1]-a[c+1])*k); } else q=trail[trail.length-1].slice(1);
        if(!me) me=q.slice(); const k=ease(dt,.06); me[0]+=(q[0]-me[0])*k; me[1]+=(q[1]-me[1])*k; me[2]+=wrap(q[2]-me[2])*k; }
      else me=P.predictStep(s,dt,t,null).slice();
      if(prev){ const u=[(me[0]-prev[0])/dt,(me[1]-prev[1])/dt]; if(v){ const a=Math.hypot(u[0]-v[0],u[1]-v[1]); if(a>.05) jumps++; acc+=(a/dt)**2; const r=truth(t-base); err+=Math.hypot(me[0]-r[0],me[1]-r[1])**2; n++; } v=u; }
      prev=me.slice(); }
    console.log(name.padEnd(12),kind,' jumps/min',(jumps/(n*dt)*60).toFixed(0).padStart(4),' rms accel',Math.sqrt(acc/n).toFixed(2),'m/s^2  off from the robot',(100*Math.sqrt(err/n)).toFixed(1),'cm'); } }
