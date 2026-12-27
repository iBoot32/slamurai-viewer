// Stands in for the robot at /?replay: plays a recorded drive in a loop (replay.json), and after Scan the same drive as a scan (scan.json). Nothing here reaches the robot.
let REC=null, SETS=null, clock=0, idx=0, fake=null, goalSet=null;
// ?jitter=1 or 2: a made-up network delay on the poses, the same on every run. Order is kept, as over ssh
const NET=[[0,0,0],[.03,.09,.02],[.05,.18,.05]][+new URLSearchParams(location.search).get('jitter')||0]; let seed=1, lastAt=0;
const rnd=()=>(seed=(seed*16807)%2147483647)/2147483647;
const deliver=m=>fake.onmessage({data:JSON.stringify(m)});
const give=m=>{ if(m.k==='state'&&goalSet&&mode==='nav') m={...m,...goalSet}; if(m.k!=='state'||!NET[0]) return deliver(m);
  const t=performance.now(), at=Math.max(lastAt+1,t+1000*(NET[0]+rnd()*NET[1]+(rnd()<NET[2]?.3:0))); lastAt=at; setTimeout(deliver,at-t,{...m,t:t/1000}); }, tellMode=(mode,busy='',steps=[],step=0)=>give({k:'mode',mode,busy,note:'',steps,step});
window.WebSocket=class{ constructor(){ this.readyState=1; fake=this; Promise.all(['replay','scan'].map(f=>fetch('/replay/'+f+'.json').then(r=>r.json()))).then(d=>{ SETS=d; REC=d[0]; this.onopen(); give({k:'link',up:true}); tellMode('nav'); jump(0); }); }
  send(s){ const m=JSON.parse(s); if(m.k==='beat'||(m.k==='drive'&&!m.x&&!m.y&&!m.w)) return; window.sent=m;
    if(m.k==='scan') this.go(1,'scan','Starting the scan',['Stop navigation','Start the scan programs','Wait for the first map']); else if(m.k==='save') this.go(0,'nav','Saving the map',['Save the map','Stop the scan','Start navigation','Find the robot on the map']); else if(m.k==='nav') this.go(0,'nav','Starting navigation',['Stop the scan','Start navigation','Find the robot on the map']);
    else { const h=$('hint'); h.textContent='Replay: this does not reach the robot.'; clearTimeout(this.t); this.t=setTimeout(()=>{ h.textContent=''; },1800); } }
  go(i,mode,text,steps){ const keep=REC; REC=null; const from=keep===SETS[1]?'scan':'nav'; steps.forEach((_,n)=>setTimeout(()=>tellMode(from,text,steps,n),n*350)); setTimeout(()=>{ REC=SETS[i]; tellMode(mode); jump.map=0; jump(0); },1500); } };
function jump(t){ const l={}; idx=0; while(idx<REC.length&&REC[idx][0]<=t){ const m=REC[idx++][1]; l[m.k]=m; } if(window.wipe) wipe(); else { been.length=0; cells.clear(); path=null; clear=true; } trail.length=0; me=null; if(jump.map&&REC===SETS[0]) delete l.map; else fresh=true; jump.map=1; for(const k of ['map','state','plan','scan','field','health']) if(l[k]) give(l[k]); clock=t; }
setInterval(()=>{ if(!REC) return; clock+=.04; if(clock>REC[REC.length-1][0]+2) return jump(0); while(REC&&idx<REC.length&&REC[idx][0]<=clock) give(REC[idx++][1]); },40);
// a made-up camera for the replay: looks at the walls of the map, a floor and a red box 1.2 m ahead on the left, with the size, the place and the depth noise of a D455
const EYE=[.1554,-.0115,.1647], KF=[212,212,212,120], TF=[0,0,1,EYE[0], -1,0,0,EYE[1], 0,-1,0,EYE[2]], BOX=[1.2,.35,0,1.5,.65,.3];
let THINGS=null;             // {at: place and direction, b: x y z from, x y z to}
function look(p,noise=.006,things=[{at:p,b:BOX}]){                  // one ray per 2 x 2 pixels
  const W=212, H=120, c=Math.cos(p[2]), s=Math.sin(p[2]), z=new Uint16Array(106*60), cv=document.createElement('canvas'); cv.width=W; cv.height=H; const g=cv.getContext('2d'), im=g.createImageData(W,H);
  for(let i=0;i<W;i++){ const dy=-(2*i+1-KF[2])/KF[0]; let far=9; for(let d=.1;d<6;d+=.02){ const X=EYE[0]+d, Y=EYE[1]+d*dy, a=Math.floor((p[0]+c*X-s*Y-near.ox)/near.R), b=Math.floor((p[1]+s*X+c*Y-near.oy)/near.R); if(a>=0&&b>=0&&a<near.w&&b<near.h&&near.occ[b*near.w+a]){ far=d; break; } }
    for(let j=0;j<H;j++){ const dz=-(2*j+1-KF[3])/KF[1], fl=dz<0?-EYE[2]/dz:9, ce=dz>0?(2.4-EYE[2])/dz:9; let d=Math.min(far,fl,ce), col=d===fl?[120,88,60]:d===ce?[210,210,205]:[196,186,170];
      const h=EYE[2]+d*dz, across=EYE[1]+d*dy; if(d===fl&&Math.floor((c*(EYE[0]+d)-s*across+p[0])/.12)%2) col=[104,76,52]; if(d===far&&h<.1) col=[245,245,245];
      for(const h of things){ const C=Math.cos(h.at[2]), D=Math.sin(h.at[2]), X=p[0]+c*EYE[0]-s*EYE[1]-h.at[0], Y=p[1]+s*EYE[0]+c*EYE[1]-h.at[1], U=c-s*dy, V=s+c*dy, B=h.b; let lo=0, hi=9;
        for(const [o,v,a,b] of [[C*X+D*Y,C*U+D*V,B[0],B[3]],[C*Y-D*X,C*V-D*U,B[1],B[4]],[EYE[2],dz,B[2],B[5]]]){ const w=v||1e-9, q=[(a-o)/w,(b-o)/w].sort((x,y)=>x-y); lo=Math.max(lo,q[0]); hi=Math.min(hi,q[1]); } if(lo<hi&&lo<d){ d=lo; col=h.c||[200,40,35]; } }
      const k=4*(j*W+i); im.data.set([...col,255],k); if(i%2===0&&j%2===0&&(i>>1)<106) z[(j>>1)*106+(i>>1)]=d<6?1000*(d+(Math.random()+Math.random()-1)*noise*d*d):0; } }
  g.putImageData(im,0,0); const big=document.createElement('canvas'); big.width=424; big.height=240; big.getContext('2d').drawImage(cv,0,0,424,240); const by=new Uint8Array(z.buffer); let t=''; for(let k=0;k<by.length;k++) t+=String.fromCharCode(by[k]);
  return {k:'camera',p,T:TF,K:KF,w:424,h:240,g:4,gw:106,gh:60,z:btoa(t),jpg:big.toDataURL('image/jpeg',.6).split(',')[1]}; }
setInterval(()=>{ if(!REC||!watch||!near||!S.pose) return;
  if(!THINGS&&path&&path.length>9){ const at=(l,o)=>{ const a=ahead(); let i=1, d=0; while(i<a.length-2&&d<l) d+=Math.hypot(a[i+1][0]-a[i][0],a[++i][1]-a[i-1][1]); const w=Math.atan2(a[i][1]-a[i-1][1],a[i][0]-a[i-1][0]); return [a[i][0]-o*Math.sin(w),a[i][1]+o*Math.cos(w),w]; };
    THINGS=[{at:at(1.6,.3),b:[-.13,-.06,0,.13,.06,.1],c:[60,90,150]},{at:at(2.4,-.35),b:[-.02,-.25,.1,.02,.25,.13],c:[70,60,50]}]; }      // a shoe, 10 cm high, and the rung of a chair, 10 to 13 cm above the floor
  give(look([...S.pose],.006,THINGS||[])); },200);
