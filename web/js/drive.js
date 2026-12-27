// time left, joystick, keys, start
// ---- time and distance left: path length over the usual driving speed
let etaT=0, still=0;
function eta(dt,t){
  const on=$('nav').textContent==='Driving'; usual(dt,on); if(t-etaT<.5) return; etaT=t; const p=ahead(); let L=0; for(let i=1;i<p.length;i++) L+=Math.hypot(p[i][0]-p[i-1][0],p[i][1]-p[i-1][1]);
  const s=Math.max(1,Math.round(L/avg)); $('eta').textContent=!on||L<.05?'':(still>2?'Waiting':s<60?s+' s':Math.floor(s/60)+':'+String(s%60).padStart(2,'0')+' min')+' \u00b7 '+L.toFixed(1)+' m'+(S.stops.length?' \u00b7 '+S.stops.length+' more':''); }
let waitK=0;                                 // 0 = driving, 1 = waiting: the path bar turns orange
function usual(dt,on){ waitK+=((on&&still>2?1:0)-waitK)*ease(dt,.3);  still=on&&speed<.03?still+dt:0; if(on&&speed>.05){ avg=clamp(avg+(speed-avg)*ease(dt,8),.08,.4); localStorage.pace=avg.toFixed(3); } }

// ---- driving: hold to move, let go to stop
const D={x:0,y:0,w:0}; let kx=0, ky=0, kw=0, was=false; const keys=new Set();
function stick(el,move,free){ const kn=el.querySelector('.knob'); let id=null;
  const set=e=>{ const r=el.getBoundingClientRect(), [px,py]=move(e.clientX-r.left-r.width/2,e.clientY-r.top-r.height/2,r); kn.style.transform='translate('+px+'px,'+py+'px)'; };
  const up=()=>{ id=null; kn.style.transform=''; free(); drive(); };
  el.onpointerdown=e=>{ if(id!==null) return; id=e.pointerId; el.setPointerCapture(id); set(e); drive(); }; el.onpointermove=e=>{ if(e.pointerId===id){ set(e); if(!was) drive(); } }; el.onpointerup=el.onpointercancel=el.onlostpointercapture=e=>{ if(e.pointerId===id) up(); }; return up; }
const dead=v=>Math.abs(v)<.1?0:v;
const joyUp=stick($('joy'),(x,y,r)=>{ const m=r.width/2-22, l=Math.hypot(x,y), k=l>m?m/l:1; x*=k; y*=k; const on=Math.hypot(x,y)/m>=.1; D.x=on?-y/m:0; D.y=on?-x/m:0; return [x,y]; },()=>{ D.x=D.y=0; });
const turnUp=stick($('turn'),(x,y,r)=>{ const m=r.width/2-18; x=Math.max(-m,Math.min(m,x)); D.w=dead(-x/m); return [x,0]; },()=>{ D.w=0; });
function drive(){ let x=D.x+kx, y=D.y+ky; const w=D.w+kw, l=Math.max(1,Math.hypot(x,y)); x/=l; y/=l;
  const on=!!(x||y||w); if(on||was) send({k:'drive',x:x*VMAX,y:y*VMAX,w:w*WMAX,t:now()}); was=on; }
function rest(){ keys.clear(); kx=ky=kw=0; joyUp(); turnUp(); }
function keyset(){ const h=(...k)=>k.some(c=>keys.has(c))?1:0; kx=h('KeyW','ArrowUp')-h('KeyS','ArrowDown'); ky=h('KeyA','ArrowLeft')-h('KeyD','ArrowRight'); kw=h('KeyQ')-h('KeyE'); drive(); }
const MOVE=/^(Key[WASDQE]|Arrow(Up|Down|Left|Right))$/;
addEventListener('keydown',e=>{ if(e.ctrlKey||e.metaKey||e.altKey) return; if(e.code==='Escape'){ if(held){ held=ghost=null; hint(); } if(add){ unpress(); finger=null; tap=null; } if(arm) setArm(arm); return; } if(MOVE.test(e.code)){ e.preventDefault(); if(!e.repeat){ keys.add(e.code); keyset(); } } });
addEventListener('keyup',e=>{ if(keys.delete(e.code)) keyset(); });
addEventListener('blur',rest); document.addEventListener('visibilitychange',()=>{ if(document.hidden) rest(); }); addEventListener('contextmenu',e=>e.preventDefault());
$('stop').onclick=()=>{ want=null; rest(); send({k:'stop'}); };
setInterval(()=>{ if(was) drive(); },100); setInterval(()=>send({k:'beat',t:now(),cam:watch?1:0}),1000);
chips(); connect(); frame();
