// settings, looks, connection to the server, incoming messages
const $=id=>document.getElementById(id), S={scan:null,stops:[],left:[],boxes:[],places:{},back:null,route:[],loc:null}, VMAX=0.3, WMAX=1.5, DPR=Math.min(devicePixelRatio||1,2);
let ws, me=null, arm=null, ghost=null, cam=null, near=null, bounds=null;
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a)), now=()=>performance.now()/1000;
function send(m){ if(ws&&ws.readyState===1) ws.send(JSON.stringify(m)); }

// ---- looks. 3D colours, side = brightness of the wall sides (top, foot) x 2, edge = drawn outlines, view = [rad down, zoom, zoom when tall], map = [back, wall, floor, path, goal, robot, scan], start = size of the map, still = the camera does not turn
const LOOK={bg:[.066,.078,.094],floor:[.16,.182,.21],grid:[.42,.5,.6],gridA:.16,wall:[.55,.605,.69],side:[.74,.42,.82,.48],rim:[.74,.8,.88],shell:[.80,.83,.88],deck:[.45,.55,.7],nose:[.35,.75,1],path:[.265,.81,.585],goal:[.64,.52,1],been:[.45,.58,.54],line:[.5,.85,1],cell:[.9,.5,.27],view:[.8,1,1.9],map:['#14171b','#8c9ab0','#2b3038','#44cf95','#a385ff','#3f9cf5','#e68045']};

// ---- connection
let fails=0;
function connect(){
  ws=new WebSocket((location.protocol==='https:'?'wss://':'ws://')+location.host+'/ws');
  ws.onopen=()=>{ fails=0; }; ws.onmessage=e=>take(JSON.parse(e.data));
  ws.onclose=()=>{ label('Reconnecting',true); rest(); if(++fails===4) location.reload(); setTimeout(connect,1000); };
}
function label(t,bad){ if(S.loc){ t=S.loc.text; bad=false; }      // while the robot finds itself, that is the status
   if($('nav').textContent!==t) $('nav').textContent=t; $('nav').classList.toggle('bad',!!bad); }
const bytes=b=>Int8Array.from(atob(b),c=>c.charCodeAt(0));
let link=false, mode='nav', busy='', lastNav='', want=null, told=null;      // told = the failure already shown, null until the first message, so an old one is not shown on opening
const trail=[];
function card(text,...acts){ const c=$('card'), [p,d]=c.children; c.hidden=!text; $('hint').style.visibility=text?'hidden':''; if(!text) return; p.textContent=text; d.replaceChildren(...acts.map(([t,f],i)=>{ const b=document.createElement('button'); b.textContent=t; if(!i) b.className='main'; b.onclick=()=>{ card(); if(f) f(); }; return b; })); }
let busyT=0, busyI=0;
function steps(m){                           // what the robot is doing while it switches between navigation and scan
  const s=$('steps'), show=!!(m&&m.busy&&m.steps&&m.steps.length); if(show&&s.hidden) busyT=Date.now(); s.hidden=!show; clearInterval(busyI); if(!show) return;
  s.firstElementChild.replaceChildren(...m.steps.map((t,i)=>{ const l=document.createElement('li'); l.textContent=t; l.className=i<m.step?'done':i===m.step?'now':''; return l; }));
  const tick=()=>{ s.lastElementChild.textContent=Math.round((Date.now()-busyT)/1000)+' s, usually about 40 s'; }; tick(); busyI=setInterval(tick,1000); }
function modes(m){                           // navigation, scan, or nothing running on the robot
  const was=mode; mode=m.mode; busy=m.busy; const on=k=>!busy&&mode===k; for(const [b,k] of [['goal','nav'],['pose','nav'],['nogo','nav'],['places','nav'],['scan','nav'],['more','nav'],['save','scan'],['quit','scan'],['begin',null]]) $(b).hidden=!on(k);
  if(!on('nav')){ if(arm) setArm(arm); ghost=null; } if(m.note) card(m.note,['OK']);
  steps(m); if(was!==mode||!busy) hint();
  if(busy) label(busy); else if(mode==='scan') label(S.pose?'Scanning':'Waiting for the map'); else if(!mode) label('Navigation is off',true);
  if(busy||was!==mode){ $('go').hidden=$('back').hidden=true; S.stops=[]; S.left=[]; add=false; fresh=true; want=null; clear=true; cells.clear(); missed.clear(); S.scan=null; soft=[]; old=[]; line=[]; }
  if(was!==mode&&mode){ trail.length=0; S.pose=null; me=null; fresh=true; } }
const correct={x:0,y:0,a:0};                 // what is left of a position correction, it fades out
function place(p){                           // a new pose. A step the robot cannot drive in 0.1 s is a correction (AMCL): glide over it
  S.pose=p; if(!p) return; const t=now(), l=trail[trail.length-1];
  if(l){ const dt=Math.max(t-l[0],.1), dx=p[0]-l[1], dy=p[1]-l[2], da=wrap(p[2]-l[3]), d=Math.hypot(dx,dy); if(d>1) trail.length=0; else if(d>2*VMAX*dt||Math.abs(da)>2*WMAX*dt){ for(const q of trail){ q[1]+=dx; q[2]+=dy; q[3]+=da; } correct.x-=dx; correct.y-=dy; correct.a-=da; } }
  trail.push([t,...p]); if(trail.length>12) trail.shift(); }
function take(m){
  if(m.k==='link'){ link=m.up; if(!link){ steps(); S.loc=null; $('prog').hidden=true; label('No robot yet',true); S.scan=null; want=null; } }
  else if(m.k==='health'){ $('bat').firstElementChild.textContent=m.bat===null?'':m.bat+'%'; $('cell').firstElementChild.style.width=(m.bat||0)+'%'; $('bat').className=m.bat!==null&&m.bat<=15?'low':''; }
  else if(m.k==='mode') modes(m);
  else if(m.k==='state'){ place(m.pose); if(m.pose) predictFix(PRED,m.pose,now(),m.t); S.blocked=m.blocked; S.route=m.route||[]; S.goal=S.route.length?S.route[S.route.length-1]:m.goal; S.stops=m.stops||[]; S.left=m.left||[]; $('go').hidden=!S.left.length||m.nav==='Failed'||!!want; S.back=m.back; $('back').hidden=mode!=='nav'||!!busy||!!want||!!m.goal||!m.back||!m.pose||Math.hypot(m.back[0]-m.pose[0],m.back[1]-m.pose[1])<.3; if(link&&!busy&&mode==='scan') label(m.pose?'Scanning':'Waiting for the map'); if(!link||busy||mode!=='nav') return; label(m.pose?m.nav:'No position',!m.pose||m.nav==='Failed');
    if(m.nav==='Failed'&&m.gid!==told){ if(told!==null){ const n=S.left.length; want=null; card(m.why||'It could not get there.',...(n?[['Retry',()=>resume()]]:[]),...(n>1?[['Next stop',()=>resume(true)]]:[]),['Close']); } } if(told===null||m.nav==='Failed') told=m.nav==='Failed'?m.gid:0; lastNav=m.nav; }
  else if(m.k==='scan') { S.scan=m; seen(m); }
  else if(m.k==='loc'){ S.loc=m.step?m:null; $('prog').hidden=!S.loc; $('prog').firstElementChild.style.width=(S.loc?[0,12,45,72,90,100][m.step]:0)+'%'; if(S.loc) label(m.text); else if(busy) label(busy); }
  else if(m.k==='nogo') S.boxes=m.boxes;
  else if(m.k==='places') { S.places=m.places; chips(); }
  else if(m.k==='alert'){ want=null; card(m.note,['OK']); }
  else if(m.k==='plan'){ newPath(S.route.length&&m.pts.length?m.pts.concat(...S.route.map(q=>q.slice(0,2))):m.pts); const n=m.pts.length; if(want&&n>1&&Math.hypot(m.pts[n-2]-want[0],m.pts[n-1]-want[1])<.5) want=null; }
  else if(m.k==='camera') sight(m);
  else if(m.k==='eye'){ if(watch) tip(m.note); }
  else if(m.k==='map'){ S.map=raster(m); buildWalls(m); }
}

