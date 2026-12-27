// things that glide: path, lidar line, obstacles, trail
// ---- things that glide: path, lidar line, obstacles, closeness
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v)), ease=(dt,tau)=>1-Math.exp(-dt/tau), mix=(a,b,k)=>a.map((v,i)=>v+(b[i]-v)*k);
const PN=90; let path=null, pathTo=null, pathA=0, clear=true, gone=[], goneA=0, reveal=1, fresh=true;
function newPath(p){                         // same number of points for every path, so each point can glide to its new place
  if(p.length<4){ clear=true; return; }
  const q=[],d=[0]; for(let i=0;i<p.length;i+=2){ q.push([p[i],p[i+1]]); if(i) d.push(d[d.length-1]+Math.hypot(p[i]-p[i-2],p[i+1]-p[i-1])); }
  const L=d[d.length-1]; if(L<.02) return; let to=[]; for(let i=0,j=0;i<PN;i++){ const w=L*i/(PN-1); while(j<d.length-2&&d[j+1]<w) j++; const k=clamp((w-d[j])/Math.max(d[j+1]-d[j],1e-6),0,1); to.push(mix(q[j],q[j+1],k)); }
  for(let n=0;n<3;n++) to=to.map((v,i)=>i&&i<PN-1?[(to[i-1][0]+2*v[0]+to[i+1][0])/4,(to[i-1][1]+2*v[1]+to[i+1][1])/4]:v);     // rounds the grid steps
  const other=path&&!clear&&to.some(q=>Math.min(...path.map(e=>Math.hypot(e[0]-q[0],e[1]-q[1])))>2*HULL);                // more than the robot's own width away = another way
  if(other){ gone=ahead(); goneA=pathA; } if(clear||!path||other){ path=to.map(q=>[...q]); reveal=0; }                     // a new way is drawn from the robot on
  pathTo=to; clear=false;
}
function ahead(){                            // the part of the path still to drive
  if(!path||!me||pathA<.02) return []; let b=0,m=1e9; path.forEach((q,i)=>{ const d=Math.hypot(q[0]-me[0],q[1]-me[1]); if(d<m){ m=d; b=i; } }); return [[me[0],me[1]],...path.slice(b+1)]; }
const HULL=.172, FAR=.5, CLOSE=.05, closeness=r=>clamp((FAR-(r-HULL))/(FAR-CLOSE),0,1);      // 0 at 0.5 m from the body, 1 at 5 cm
const heat=l=>l<.5?mix([1,.85,.25],[1,.55,.15],l*2):mix([1,.55,.15],[1,.2,.18],l*2-1);
const BN=72, glow=new Float32Array(BN), cells=new Map(); let line=[], soft=[], old=[], blend=1, gap=.14, scanT=0;      // gap = s between scans, the line needs just that long to its new place
function seen(m){                            // a new scan: world points, and cells for hits that are not on the map
  const [x,y,a]=m.p, p=m.pts, c=Math.cos(a), s=Math.sin(a), t=now(), was=shown(); line=[]; blend=0; gap+=(clamp(t-scanT,.1,.4)-gap)*.3; scanT=t;
  for(let i=0;i<p.length;i+=2){ const X=x+(c*p[i]-s*p[i+1])/100, Y=y+(s*p[i]+c*p[i+1])/100; line.push([X,Y]);
    if(!near||Math.hypot(p[i],p[i+1])>400) continue; const u=Math.floor((X-near.ox)/near.R), v=Math.floor((Y-near.oy)/near.R); if(u>=0&&v>=0&&u<near.w&&v<near.h&&near.g[v*near.w+u]) continue;
    const k=Math.floor(X/.05)+','+Math.floor(Y/.05), o=cells.get(k); if(o) o.t=t; else if(cells.size<1500) cells.set(k,{x:Math.floor(X/.05)*.05,y:Math.floor(Y/.05)*.05,h:0,t}); }
  soft=smoothLine(line); const used=new Set(), grid=new Map(), G=(x,y)=>Math.floor(x/.15)*1e4+Math.floor(y/.15); was.forEach((o,i)=>{ const k=G(o[0],o[1]), l=grid.get(k); if(l) l.push(i); else grid.set(k,[i]); });       // each point starts at the closest point of the line before, up to 0.15 m away. No such point: it fades in, and old points nobody took fade out
  for(const q of soft){ let b=-1,m=.15*.15; for(let i=-1;i<2;i++) for(let j=-1;j<2;j++) for(const n of grid.get(G(q[0]+i*.15,q[1]+j*.15))||[]){ const X=was[n][0]-q[0], Y=was[n][1]-q[1], d=X*X+Y*Y; if(d<m){ m=d; b=n; } } if(b>=0) used.add(b); q.push(b<0?q[0]:was[b][0],b<0?q[1]:was[b][1],b<0?0:was[b][2]); }
  old=was.map((o,i)=>[o[0],o[1],used.has(i)||(used.has(i-1)&&used.has(i+1))?0:o[2]]);
}
const shown=()=>soft.map(q=>[q[2]+(q[0]-q[2])*blend,q[3]+(q[1]-q[3])*blend,q[4]+(1-q[4])*blend]);      // x y brightness now
function smoothLine(p){ return p.map((q,i)=>{ let x=0,y=0,n=0; for(let j=-2;j<3;j++){ const v=p[i+j]; if(v&&Math.hypot(v[0]-q[0],v[1]-q[1])<.12){ x+=v[0]; y+=v[1]; n++; } } return [x/n,y/n]; }); }
const later=[], q0=(q,t)=>q.t!==t&&q.k<.02;      // the stops after this goal, faded out ones are dropped
const mark=[], been=[], KEEP=10; let speed=0, pace=0;      // driven way: a point each 4 cm, kept 10 s
function trailLine(p){                       // the driven way as drawn: wiggles rounded off, and cut where it doubles back, so it never folds over itself
  const m=p.map((q,i)=>{ const k=Math.min(3,i,p.length-1-i), a=p.slice(i-k,i+k+1); return [a.reduce((s,v)=>s+v[0],0)/a.length, a.reduce((s,v)=>s+v[1],0)/a.length, q[2]]; }), out=m.slice(-1); let ux=0, uy=0;
  for(let i=m.length-2;i>=0;i--){ const l=out[out.length-1], x=m[i][0]-l[0], y=m[i][1]-l[1], d=Math.hypot(x,y); if(d<.06) continue; if(x*ux+y*uy<-.5*d) break; ux=x/d; uy=y/d; out.push(m[i]); }      // newest first; turning back by more than 120 deg ends it
  return out.reverse(); }
function motion(dt,t){                       // speed over the last 0.5 s, and the trail
  const e=trail[Math.max(0,trail.length-6)], l=trail[trail.length-1], T=l[0]-e[0]; speed=T>.2&&t-l[0]<1?Math.hypot(l[1]-e[1],l[2]-e[2])/T:0; pace+=(speed-pace)*ease(dt,.5);
  const b=been[been.length-1], d=b?Math.hypot(me[0]-b[0],me[1]-b[1]):1; if(d>1) been.length=0; if(d>.04) been.push([me[0],me[1],t]); while(been.length&&t-been[0][2]>KEEP) been.shift(); }
function glide(dt,t){
  if(me&&trail.length) motion(dt,t); eta(dt,t); settle(dt,t);                        // one step of every animation
  pathA+=((clear?0:1)-pathA)*ease(dt,.25); goneA*=1-ease(dt,.2); reveal=Math.min(1,reveal+dt/.7);
  const g=want||(mode==='nav'?S.goal:null), at=mark[mark.length-1]; if(!g&&at&&!at.ok&&$('nav').textContent==='Arrived') at.ok=t; if(g){ if(!at||at.ok||Math.hypot(at.x-g[0],at.y-g[1])>.05){ const i=later.findIndex(q=>Math.hypot(q.x-g[0],q.y-g[1])<.01); if(i>=0&&at&&!at.ok&&S.goal) at.ok=t; mark.push({x:g[0],y:g[1],k:i<0?0:later.splice(i,1)[0].k,t}); } } mark.forEach((q,i)=>{ q.k+=(((g&&i===mark.length-1)||t-q.ok<1.2?1:0)-q.k)*ease(dt,q.ok?.4:.15); });      // arrived: green for 1.2 s, then it fades
  S.stops.forEach((s,i)=>{ let q=later.find(q=>q.x===s[0]&&q.y===s[1]); if(!q) later.push(q={x:s[0],y:s[1],k:0}); q.n=i+1; q.t=t; }); for(const q of later) q.k+=((q.t===t?1:0)-q.k)*ease(dt,.15); for(let i=later.length;i--;) if(q0(later[i],t)) later.splice(i,1);
  while(mark.length&&mark[0].k<.02&&(!g||mark.length>1)) mark.shift(); if(want&&t-want[2]>8) want=null;
  if(path&&pathTo){ const k=ease(dt,.28); path.forEach((q,i)=>{ q[0]+=(pathTo[i][0]-q[0])*k; q[1]+=(pathTo[i][1]-q[1])*k; }); }
  if(!me) return;
  grow=Math.min(1,grow+dt/.9);
  blend=Math.min(1,blend+dt/gap); { const p=S.scan?line.map(q=>Math.hypot(q[0]-me[0],q[1]-me[1])).sort((a,b)=>a-b):[], m=p.length?p[p.length>>1]:1.4; air+=(.9+.25*clamp((m-.73)/1.22,0,1)-air)*ease(dt,2.5); } const k=ease(dt,.16); for(const [key,o] of cells){ o.h+=((t-o.t<.8?1:0)-o.h)*k; if(o.h<.02&&t-o.t>.8) cells.delete(key); }
  const lev=new Float32Array(BN); for(const q of S.scan?line:[]){ const dx=q[0]-me[0], dy=q[1]-me[1], r=Math.hypot(dx,dy); if(r<HULL||r>HULL+FAR) continue; const i=Math.floor((Math.atan2(dy,dx)/(2*Math.PI)+1)*BN)%BN; lev[i]=Math.max(lev[i],closeness(r)); }
  const n=i=>lev[(i+BN)%BN]; for(let i=0;i<BN;i++){ const w=Math.max(n(i),.8*Math.max(n(i-1),n(i+1)),.45*Math.max(n(i-2),n(i+2)),.15*Math.max(n(i-3),n(i+3))); glow[i]+=(w-glow[i])*ease(dt,.14); }
}

