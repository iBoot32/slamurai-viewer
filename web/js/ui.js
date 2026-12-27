// buttons, taps, goals and stops
// ---- the bar: --p = size of the map part, kept for each way the screen is turned
const KEY=()=>innerWidth>innerHeight?'map_wide':'map_tall'; let Z=null, zKey='';
function size(){
  const w=innerWidth, h=innerHeight, wide=w>h, joy=wide?Math.min(140,.34*h):112;
  const [lo,hi,std]=wide?[170,.6*w,230]:[joy+46,Math.min(h-200,w-24+joy+10),joy+46];
  if(zKey!==KEY()){ zKey=KEY(); Z=parseFloat(localStorage[zKey]); if(!Number.isFinite(Z)) Z=std; } size.std=std; Z=clamp(Z,lo,Math.max(lo,hi));
  const b=document.body; b.style.setProperty('--p',Z+'px'); b.style.setProperty('--joy',joy+'px'); b.classList.toggle('big',!wide&&Z-joy-10>w-36-joy); place3d(); }      // big: from here a full-width map is the larger one
{ const el=$('bar'); let id=null, p0=0, z0=0; const along=e=>-(innerWidth>innerHeight?e.clientX:e.clientY), keep=()=>{ localStorage[zKey]=Z; };
  el.onpointerdown=e=>{ e.preventDefault(); id=e.pointerId; el.setPointerCapture(id); p0=along(e); z0=Z; }; el.onpointermove=e=>{ if(e.pointerId===id){ Z=z0+along(e)-p0; size(); } }; el.onpointerup=el.onpointercancel=e=>{ if(e.pointerId===id){ id=null; keep(); } };
  el.ondblclick=()=>{ Z=size.std; size(); keep(); }; el.onkeydown=e=>{ const d={ArrowUp:20,ArrowLeft:20,ArrowDown:-20,ArrowRight:-20}[e.code]; if(d){ e.preventDefault(); e.stopPropagation(); Z+=d; size(); keep(); } }; }      // these arrows must not drive the robot
addEventListener('resize',size); size(); orb.z=home.z;

let told1=false;                             // the way to add stops, told once
function goTo(x,y,a){ card(); $('go').hidden=true; want=[x,y,now()]; send({k:'goal',x,y,a}); if(!told1){ told1=true; tip(matchMedia('(pointer:coarse)').matches?'Hold a spot to add a stop':'Shift click or hold to add a stop'); } }
function resume(skip){ const g=S.left[skip?1:0]; if(!g) return; card(); $('go').hidden=true; want=[g[0],g[1],now()]; send({k:'resume',skip:!!skip}); }      // the robot keeps the list
const setMore=v=>{ document.body.classList.toggle('more',v); $('more').setAttribute('aria-expanded',v); }; $('more').onclick=()=>setMore(!document.body.classList.contains('more'));
let fps=false; $('fps').onclick=()=>{ fps=!fps; setMore(false); $('fps').setAttribute('aria-pressed',fps); };      // drive view: the 3D map from the robot's own eye, no camera needed
$('full').hidden=!document.fullscreenEnabled; $('full').onclick=()=>{ setMore(false); if(document.fullscreenElement) document.exitFullscreen(); else document.documentElement.requestFullscreen(); };
$('eye').onclick=()=>{ watch=!watch; setMore(false); $('eye').setAttribute('aria-pressed',watch); send({k:'beat',t:now(),cam:watch?1:0}); if(!watch){ film.n=0; missed.clear(); upload('missed',[]); setEyes(false); $('seen').hidden=true; } };
$('seen').onclick=()=>setEyes(!eyes);
setInterval(()=>{ if(watch&&now()-seenT>2){ if(eyes) tip('The camera picture stopped'); setEyes(false); $('seen').hidden=true; } },1000);      // an old picture is not shown
$('scan').onclick=()=>{ setMore(false); card('Start a new scan? Navigation stops, then you drive the robot past every wall with the joystick. The current map stays until you save.',['Start scan',()=>send({k:'scan'})],['Close']); };
$('save').onclick=()=>card('Save this map and use it from now on? The old map is kept on the robot.',['Save',()=>send({k:'save'})],['Keep scanning']);
$('quit').onclick=()=>card('Throw this scan away and go back to the old map?',['Throw away',()=>send({k:'nav'})],['Keep scanning']); $('begin').onclick=()=>send({k:'nav'});

// ---- one tap on the map or a double tap on the 3D floor sends the robot there. After Goal or Pose one tap is enough there too. Press = position, drag on the map = direction
const HINT={goal:'Tap where the robot must go, hold to add a stop',pose:'Press where the robot is, drag to where it points',nogo:'Drag a box on the map. Tap a box to remove it',place:'Tap a spot to save it, or \u2715 to remove one'}; let from=null, finger=null;
let wait=null, again=false;                  // a single tap on the flat map waits this long for a second press: tap, then press and drag, draws a route
const unwait=()=>{ if(wait) clearTimeout(wait.t); wait=null; }; $('stop').addEventListener('click',unwait);
let stroke=null;                             // the route being drawn on the flat map, map coordinates
let area=null;                                // no-go box being drawn: two corners on the map, and where the press was
let tipT=0; const hint=()=>{ clearTimeout(tipT); $('hint').textContent=arm?HINT[arm]:mode==='scan'&&!busy?'Drive past every wall, then save the map':''; }, tip=s=>{ hint(); $('hint').textContent=s; tipT=setTimeout(hint,2500); };
function setArm(k){ arm=arm===k?null:k; finger=null; ghost=null;
  area=null; if(arm==='nogo') setMore(false); for(const b of ['goal','pose','nogo']) $(b).setAttribute('aria-pressed',arm===b); hint(); chips(); }
// ---- stops: Shift or a 0.5 s hold (the long press time of iOS) makes a press add a stop to the list. The same on a waiting stop takes it off
let add=false, holdT=0;
const stopAt=([x,y],el)=>{ const R=el===mini?Math.max(.185,12/fitMap().s):.185; return S.stops.find(q=>Math.hypot(q[0]-x,q[1]-y)<R); };      // the ring, on the map at least 24 px wide (WCAG)
function lift(el,p){ if(arm==='pose'||arm==='nogo'||arm==='place'||!p) return; const q=stopAt(p,el); add=true; ghost=q?q.slice():[...p,me?me[2]:0]; hint(); $('hint').textContent=q?'Let go to remove this stop':'Let go to add this stop'; }
function press(e,el,spot){ clearTimeout(holdT); add=false; if(e.shiftKey) lift(el,spot()); else holdT=setTimeout(()=>{ lift(el,spot()); if(add&&navigator.vibrate) navigator.vibrate(15); },500); }
function unpress(){ clearTimeout(holdT); if(add){ add=false; ghost=null; hint(); } }
function queue(q,el){ const s=stopAt(q,el); if(s) send({k:'drop',x:s[0],y:s[1]}); else if(!S.goal&&!want) goTo(...q); else if(S.stops.length>8) tip('9 stops is the most'); else send({k:'add',x:q[0],y:q[1],a:q[2]}); }
let last=null;                               // the tap before. A second one within 0.5 s (Windows double-click time) and 24 px (WCAG smallest target) is a double click
function drop(p,el,[x,y]){ const q=[p[0],p[1],p.length>2?p[2]:me?me[2]:0], t=now(), k=add?'add':arm||(el===mini?'goal':null), was=last, twice=!!was&&was.el===el&&t-was.t<.5&&Math.hypot(x-was.x,y-was.y)<24; last=twice?null:{el,x,y,t,k}; unpress(); ghost=null;
  if(k==='nogo'){ tip('Draw no-go areas on the flat map'); return; }
  if(twice&&was.k) return;      // the first tap already sent it
  if(!k&&!twice){ tip('Double tap to send the robot'); return; } if(arm) setArm(arm); else hint(); if(k!=='pose'&&noGo(q)){ tip('That is in a no-go area'); return; } if(k==='place') ask({x:q[0],y:q[1],a:q[2]}); else if(k==='pose') send({k,x:q[0],y:q[1],a:q[2]}); else if(k==='add') queue(q,el); else goTo(...q); }
function follow(s){                          // the stroke as points 0.3 m apart, only those on open floor. The robot keeps them to itself and follows
  const p=[s[0]]; let from=s[0]; for(let i=1;i<s.length;i++){ const b=s[i]; let d=Math.hypot(b[0]-from[0],b[1]-from[1]); while(d>=.3){ const k=.3/d; from=[from[0]+(b[0]-from[0])*k,from[1]+(b[1]-from[1])*k]; p.push(from); d-=.3; } }
  p.push(s[s.length-1]); const q=p.filter(v=>free(v)&&room(...v)>.04).slice(0,120).map(v=>v.map(n=>Math.round(n*100)/100));
  if(q.some(noGo)) return tip('That line crosses a no-go area'); if(q.length<2) return tip('Draw on open floor'); card(); $('go').hidden=$('back').hidden=true; want=null; send({k:'route',pts:q}); }
const noGo=([x,y])=>S.boxes.some(b=>x>=b[0]-HULL&&x<=b[2]+HULL&&y>=b[1]-HULL&&y<=b[3]+HULL);
let held=null;                                // right button on the map or the 3D floor: press where the robot is, drag to where it points
function aimStart(e,el,p){ if(e.button!==2) return false; if(held||finger!==null||busy||mode!=='nav') return true; if(!p){ tip('Press open floor'); return true; }
  if(arm) setArm(arm); tap=last=null; el.setPointerCapture(e.pointerId); held={id:e.pointerId,x:e.clientX,y:e.clientY,on:false}; ghost=[...p,me?me[2]:0]; hint(); $('hint').textContent='Drag to where the robot points'; return true; }
function aimMove(e,at){ if(!held||e.pointerId!==held.id) return false; if(ghost&&(held.on||Math.hypot(e.clientX-held.x,e.clientY-held.y)>20)){ const p=at(); if(p){ held.on=true; ghost[2]=Math.atan2(p[1]-ghost[1],p[0]-ghost[0]); } } return true; }
function aimEnd(e,ok){ if(!held||e.pointerId!==held.id) return false; const q=ghost, on=held.on; held=ghost=null; hint(); if(ok&&q){ if(on) send({k:'pose',x:q[0],y:q[1],a:q[2]}); else tip('Hold right click and drag to where the robot points'); } return true; }
// ---- saved places and routes: a row of small buttons, a tap drives there. + = add and remove. The robot keeps them
function chip(text,act,label){ const b=document.createElement('button'); b.textContent=text; if(label) b.setAttribute('aria-label',label); b.onclick=act; return b; }
function ask(spot){ const name=(prompt('Name this place')||'').trim(); if(name) send({k:'mark',name,...spot}); }
function chips(){ const edit=arm==='place', list=Object.keys(S.places).sort().map(n=>chip((S.places[n].length>1?'\u21bb ':'')+n+(edit?' \u2715':''),()=>{ if(arm==='place') return send({k:'forget',name:n}); card(); $('go').hidden=$('back').hidden=true; send({k:'run',name:n}); },edit?'Remove '+n:'Go to '+n));
  if(edit&&S.goal&&S.stops.length) list.push(chip('Save this route',()=>{ setArm('place'); ask(); }));
  const plus=chip(edit?'Done':'+',()=>setArm('place'),edit?'Done':'Add or remove places'); plus.setAttribute('aria-pressed',edit); $('places').replaceChildren(...list,plus); }
$('go').onclick=()=>resume(); $('back').onclick=()=>{ card(); $('back').hidden=true; send({k:'back'}); }; $('nogo').onclick=()=>setArm('nogo'); $('goal').onclick=()=>setArm('goal'); $('pose').onclick=()=>setArm('pose');
let pan=null;                                 // middle button held: drag the flat map
mini.addEventListener('mousedown',e=>{ if(e.button===1) e.preventDefault(); });      // no browser autoscroll
mini.onpointerdown=e=>{ if(e.button===1){ if(bounds){ pan=[e.clientX,e.clientY]; mini.setPointerCapture(e.pointerId); } return; } if(bounds&&aimStart(e,mini,free(spotAt(e))?spotAt(e):null)) return;
  { const b=mini.getBoundingClientRect(); if(pinch.size<2) pinch.set(e.pointerId,[e.clientX-b.left,e.clientY-b.top]); mini.setPointerCapture(e.pointerId); if(pinch.size>1){ unpress(); finger=null; ghost=area=stroke=null; return; } }      // a second finger zooms, the first one no longer places a goal
  if(finger!==null||!bounds||busy||mode!=='nav') return; const p=spotAt(e);
  if(arm==='nogo'){ finger=e.pointerId; mini.setPointerCapture(finger); area={a:p,b:p,x:e.clientX,y:e.clientY,on:false}; return; } if(!free(p)){ tip('Tap open floor'); return; } finger=e.pointerId; mini.setPointerCapture(finger); from=[e.clientX,e.clientY]; ghost=[...p,me?me[2]:0];
  again=!!wait&&Math.hypot(e.clientX-wait.x,e.clientY-wait.y)<24; if(again) clearTimeout(wait.t); else { if(wait) wait.fire(); press(e,mini,()=>p); } };
mini.onpointermove=e=>{ if(pan){ if(e.buttons&4){ zoomMap(1,0,0,e.clientX-pan[0],e.clientY-pan[1]); pan=[e.clientX,e.clientY]; return; } pan=null; } if(pinched(e)) return; if(aimMove(e,()=>spotAt(e))) return; if(e.pointerId!==finger) return; if(area){ area.on=area.on||Math.hypot(e.clientX-area.x,e.clientY-area.y)>8; if(area.on) area.b=spotAt(e); return; } if(stroke){ const p=spotAt(e), z=stroke[stroke.length-1]; if(Math.hypot(p[0]-z[0],p[1]-z[1])>.04&&stroke.length<600) stroke.push(p); return; } if(!ghost) return; if(Math.hypot(e.clientX-from[0],e.clientY-from[1])>16){ clearTimeout(holdT); if(again){ stroke=[[ghost[0],ghost[1]],spotAt(e)]; ghost=null; return; }      /* the second press was dragged: a route */ const p=spotAt(e); ghost[2]=Math.atan2(p[1]-ghost[1],p[0]-ghost[0]); } };
mini.onpointerup=e=>{ if(e.button===1){ pan=null; return; } pinch.delete(e.pointerId); if(aimEnd(e,true)) return; if(e.pointerId!==finger) return; finger=null; if(area){ send(area.on?{k:'nogo',box:[...area.a,...area.b]}:{k:'nogo',at:area.a}); area=null; return; } if(stroke){ unwait(); again=false; if(arm) setArm(arm); last=null; follow(stroke); stroke=null; return; }
  if(!ghost) return; if(again){ again=false; ghost=null; unpress(); if(wait) wait.fire(); return; }                   // a double tap without a drag: the goal, once
  if(add||arm||Math.hypot(e.clientX-from[0],e.clientY-from[1])>16) return drop(ghost,mini,from);
  const g=ghost.slice(), f=from; unpress(); ghost=null; wait={x:f[0],y:f[1],fire:()=>{ unwait(); drop(g,mini,f); }}; wait.t=setTimeout(wait.fire,350); }; mini.onpointercancel=e=>{ pinch.delete(e.pointerId); if(aimEnd(e)) return; unpress(); finger=null; ghost=area=stroke=null; };

