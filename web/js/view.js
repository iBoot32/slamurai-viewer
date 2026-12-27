// frame loop and orbit camera
// ---- frame loop: the pose arrives 10 times per second, so glide between updates
let tl=now(), aim=null, view=null; const focus=[1e9,1e9]; const LAG=.13;       // s: draw a little in the past, always between two known poses (updates come every 0.10 to 0.11 s)
// ?smooth=new: predict.js draws the robot. Without it: between the two last poses, a little in the past
let SMOOTH=new URLSearchParams(location.search).get('smooth')==='new'; const PRED=predictor();
const abName=()=>{ $('ab').textContent='Motion '+(SMOOTH?'B':'A'); }; abName(); $('ab').onclick=()=>{ SMOOTH=!SMOOTH; PRED.p=null; abName(); };      // temporary, until one is chosen
function glidePose(t){ let i=trail.length-1; while(i>0&&trail[i-1][0]>t-LAG) i--; const b=trail[i], a=trail[i-1]; if(!a||b[0]<=t-LAG) return trail[trail.length-1].slice(1); const k=clamp((t-LAG-a[0])/Math.max(b[0]-a[0],.001),0,1); return [a[1]+(b[1]-a[1])*k,a[2]+(b[2]-a[2])*k,a[3]+wrap(b[3]-a[3])*k]; }
function frame(){
  requestAnimationFrame(frame); const t=now(), dt=Math.min(t-tl,.1); tl=t;
  if(S.pose&&trail.length){
    if(!me||Math.hypot(S.pose[0]-me[0],S.pose[1]-me[1])>1){ me=[...S.pose]; cam=aim=me[2]; correct.x=correct.y=correct.a=0; }
    if(SMOOTH){ const x=D.x+kx, y=D.y+ky, w=D.w+kw, l=Math.max(1,Math.hypot(x,y)), q=predictStep(PRED,dt,t,(x||y||w)&&!S.blocked&&!busy?[x/l*VMAX,y/l*VMAX,w*WMAX]:null); if(q) me=q.slice(); }
    else {
    const q=glidePose(t), k=ease(dt,.06), f=1-ease(dt,.3); correct.x*=f; correct.y*=f; correct.a*=f; q[0]+=correct.x; q[1]+=correct.y; q[2]+=correct.a;
    me[0]+=(q[0]-me[0])*k; me[1]+=(q[1]-me[1])*k; me[2]+=wrap(q[2]-me[2])*k;
    }
    // behind the robot: the travel direction while Nav2 drives (it can move sideways), the front of the robot with the joystick
    const e=trail[Math.max(0,trail.length-6)], l=trail[trail.length-1]; const nav=$('nav').textContent; if(nav==='Manual'||mode==='scan') aim=me[2]; else if(nav==='Driving'&&Math.hypot(l[1]-e[1],l[2]-e[2])>.04) aim=Math.atan2(l[2]-e[2],l[1]-e[1]);
    cam+=wrap(aim-cam)*ease(dt,1.2); focus[0]=me[0]; focus[1]=me[1];
  }
  glide(dt,t); if(gl) draw3d(t); draw2d();
}

// ---- camera: behind the robot. A drag looks around, wheel or pinch zooms, 5 s after the last touch it goes back
const orb={a:0,e:LOOK.view[0],z:1,t:-9}, home={e:LOOK.view[0],z:1}, Q=new Map();
const place3d=()=>{ const k=clamp((1.6-game.clientWidth/Math.max(game.clientHeight,1))/.95,0,1); home.z=LOOK.view[1]+(LOOK.view[2]-LOOK.view[1])*k; };      // a tall view is narrow, so it looks from further away: width/height 1.6 = zoom, 0.65 = zoom when tall
function settle(dt,t){ if(Q.size||t-orb.t<5) return; const k=ease(dt,.6); orb.a=wrap(orb.a-wrap(orb.a)*k); orb.e+=(home.e-orb.e)*k; orb.z+=(home.z-orb.z)*k; }
const dolly=f=>{ orb.z=clamp(orb.z*f,.5,10); orb.t=now(); };
let tap=null;
game.onpointerdown=e=>{ if(aimStart(e,game,open(e.clientX,e.clientY))) return; game.setPointerCapture(e.pointerId); tap=Q.size?null:[e.clientX,e.clientY]; Q.set(e.pointerId,[e.clientX,e.clientY]); if(!tap||busy||mode!=='nav') unpress(); else press(e,game,()=>open(...tap)); };
game.onpointermove=e=>{ if(aimMove(e,()=>ground(e.clientX,e.clientY))) return; const p=Q.get(e.pointerId); if(!p) return; const q=[e.clientX,e.clientY], span=()=>{ const [a,b]=[...Q.values()]; return Math.hypot(a[0]-b[0],a[1]-b[1]); };
  if(tap&&add){ if(ghost&&Math.hypot(q[0]-tap[0],q[1]-tap[1])>20){ const g=ground(...q); if(g) ghost[2]=Math.atan2(g[1]-ghost[1],g[0]-ghost[0]); } return; }      // adding a stop: the drag sets its direction
  if(tap&&Math.hypot(q[0]-tap[0],q[1]-tap[1])<8) return; clearTimeout(holdT); tap=null; orb.t=now(); if(Q.size===2){ const a=span(); Q.set(e.pointerId,q); dolly(a/Math.max(span(),1)); return; } Q.set(e.pointerId,q); orb.a-=(q[0]-p[0])*.008; orb.e=clamp(orb.e+(q[1]-p[1])*.006,.2,1.45); };
game.onpointercancel=e=>{ if(aimEnd(e)) return; unpress(); Q.delete(e.pointerId); orb.t=now(); };
game.onpointerup=e=>{ if(aimEnd(e,true)) return; if(tap&&add&&ghost){ const at=tap; tap=null; Q.delete(e.pointerId); drop(ghost,game,at); return; } game.onpointercancel(e); if(!tap||busy||mode!=='nav') return; const at=tap, p=open(...at); tap=null; if(p) drop(p,game,at); else tip('Tap open floor'); };
function ray(x,y){                           // from the eye through a point on the screen, or null above the horizon
  if(!view||!near) return null; const b=game.getBoundingClientRect(), {eye,f,r,u,tn}=view, i=(2*(x-b.left)/b.width-1)*b.width/b.height/tn, j=(1-2*(y-b.top)/b.height)/tn, d=f.map((v,n)=>v+r[n]*i+u[n]*j); return d[2]>-.01?null:{d,at:z=>[eye[0]+(z-eye[2])/d[2]*d[0],eye[1]+(z-eye[2])/d[2]*d[1]]}; }
const ground=(x,y)=>{ const h=ray(x,y); return h&&h.at(0); };
function open(x,y){                          // the floor under the finger, or null when a wall is in front of it
  const h=ray(x,y); if(!h) return null; const {d,at}=h, n=Math.ceil(.35*Math.hypot(d[0],d[1])/-d[2]/.025)+1; for(let k=0;k<=n;k++){ const [X,Y]=at(.35*k/n), m=Math.floor((X-near.ox)/near.R), o=Math.floor((Y-near.oy)/near.R); if(m>=0&&o>=0&&m<near.w&&o<near.h&&near.occ[o*near.w+m]) return null; } const p=at(0); return free(p)?p:null; }
game.addEventListener('wheel',e=>{ e.preventDefault(); dolly(Math.exp(e.deltaY*.001)); },{passive:false});

