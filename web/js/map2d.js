// flat map
// ---- flat map of the whole map. The bar makes it larger
const mini=$('mini'), C2=LOOK.map;
function raster(m){ const c=document.createElement('canvas'); c.width=m.w; c.height=m.h; const g=c.getContext('2d'), im=g.createImageData(m.w,m.h), d=im.data, b=bytes(m.data), rgb=h=>[1,3,5].map(i=>parseInt(h.slice(i,i+2),16)), W=rgb(C2[1]), F=rgb(C2[2]);
  for(let i=0;i<b.length;i++){ const v=b[i], q=v>=65?W:F; for(let n=0;n<3;n++) d[4*i+n]=q[n]; d[4*i+3]=v<0?0:255; } g.putImageData(im,0,0); return {c,o:m.o,w:m.w*m.res,h:m.h*m.res}; }
const zoom={k:1,x:0,y:0}, pinch=new Map();      // flat map: k = times larger, x y = px. All out = the whole map
function zoomMap(f,px,py,dx=0,dy=0){ const k=clamp(zoom.k*f,1,8), r=k/zoom.k, m=k>1||f===1?.5:0, w=mini.clientWidth, h=mini.clientHeight; zoom.x=clamp(px-(px-zoom.x)*r+dx,w*(1-k-m),w*m); zoom.y=clamp(py-(py-zoom.y)*r+dy,h*(1-k-m),h*m);      // panning may move up to half off screen; zoomed all out it centres again
  zoom.k=k; }
function pinched(e){ const p=pinch.get(e.pointerId); if(!p) return false; const b=mini.getBoundingClientRect(), n=[e.clientX-b.left,e.clientY-b.top], o=[...pinch].find(q=>q[0]!==e.pointerId); pinch.set(e.pointerId,n); if(!o) return false;
  const q=o[1], d=(a,c)=>Math.max(1,Math.hypot(a[0]-c[0],a[1]-c[1])); zoomMap(d(n,q)/d(p,q),(p[0]+q[0])/2,(p[1]+q[1])/2,(n[0]-p[0])/2,(n[1]-p[1])/2); return true; }
mini.addEventListener('wheel',e=>{ e.preventDefault(); const b=mini.getBoundingClientRect(); zoomMap(Math.exp(-e.deltaY*.002),e.clientX-b.left,e.clientY-b.top); },{passive:false});
function fitMap(){ const [x0,y0,x1,y1]=bounds, w=mini.clientWidth, h=mini.clientHeight, s=.95*Math.min(w/(x1-x0),h/(y1-y0)); return {s:s*zoom.k,x:zoom.x+zoom.k*(w/2-s*(x0+x1)/2),y:zoom.y+zoom.k*(h/2+s*(y0+y1)/2)}; }      // px = x + s*X, py = y - s*Y
function draw2d(){
  const w=Math.round(mini.clientWidth*DPR), h=Math.round(mini.clientHeight*DPR); if(mini.width!==w||mini.height!==h){ mini.width=w; mini.height=h; } const g=mini.getContext('2d'); g.setTransform(1,0,0,1,0,0); g.clearRect(0,0,w,h); g.fillStyle=C2[0]; g.fillRect(0,0,w,h); if(!S.map||!bounds||!w||!h) return;
  const v=fitMap(), px=1/v.s, k=clamp(v.s/25,.65,1); g.setTransform(v.s*DPR,0,0,-v.s*DPR,v.x*DPR,v.y*DPR); g.imageSmoothingEnabled=v.s<20; g.drawImage(S.map.c,S.map.o[0],S.map.o[1],S.map.w,S.map.h);      // k = smaller marks on a small map
  g.fillStyle='#e5594d55'; g.strokeStyle='#e5594d'; g.lineWidth=1.5*px; for(const b of area&&area.on?[...S.boxes,[...area.a,...area.b]]:S.boxes){ const x=Math.min(b[0],b[2]), y=Math.min(b[1],b[3]); g.beginPath(); g.rect(x,y,Math.abs(b[2]-b[0]),Math.abs(b[3]-b[1])); g.fill(); g.stroke(); }
  const bar=Math.max(HULL,4*k*px), hex=c=>'rgb('+c.map(v=>Math.round(v*255)).join()+')'; g.lineCap=g.lineJoin='round';
  for(let i=1;i<been.length;i++){ g.globalAlpha=.45*clamp(1-(now()-been[i][2])/KEEP,0,1); g.strokeStyle=hex(LOOK.been); g.lineCap='butt'; g.lineWidth=bar; g.beginPath(); g.moveTo(been[i-1][0],been[i-1][1]); g.lineTo(been[i][0],been[i][1]); g.stroke(); }
  { const d=Math.max(.05,1.5*px); g.fillStyle=C2[6]; for(const c of cells.values()){ g.globalAlpha=c.h; g.fillRect(c.x,c.y,d,d); } } g.globalAlpha=1;
  if(k===1&&me){ g.strokeStyle=hex(LOOK.line); g.lineWidth=1.5*px; g.beginPath(); shown().forEach((q,i,p)=>{ if(i&&Math.hypot(q[0]-p[i-1][0],q[1]-p[i-1][1])<.15) g.lineTo(q[0],q[1]); else g.moveTo(q[0],q[1]); }); g.stroke(); }
  const way=ahead(); if(way.length>1){ g.globalAlpha=.8*pathA; g.strokeStyle=C2[waitK>.5?6:3]; g.lineWidth=bar; g.beginPath(); way.forEach((q,i)=>g[i?'lineTo':'moveTo'](q[0],q[1])); g.stroke(); g.globalAlpha=1; }
  const dot=(x,y,r,c)=>{ g.fillStyle=c; g.strokeStyle=C2[2]; g.lineWidth=1.5*px; g.beginPath(); g.arc(x,y,r,0,7); g.fill(); g.stroke(); }; for(const q of mark){ g.globalAlpha=q.k; dot(q.x,q.y,7*k*px,C2[q.ok?3:4]); } for(const q of later){ g.globalAlpha=q.k; dot(q.x,q.y,8*px,C2[4]); g.save(); g.translate(q.x,q.y); g.scale(px,-px); g.fillStyle=C2[0]; g.font='600 11px system-ui'; g.textAlign='center'; g.textBaseline='middle'; g.fillText(q.n,0,.5); g.restore(); } g.globalAlpha=1;
  if(S.loc&&S.loc.cand){ const [x,y,a]=S.loc.cand, r=Math.max(.185,9*k*px); g.strokeStyle=hex(LOOK.nose); g.lineWidth=2*px; g.beginPath(); g.arc(x,y,r,0,7); g.moveTo(x,y); g.lineTo(x+r*Math.cos(a),y+r*Math.sin(a)); g.stroke(); }
  if(me){ const r=Math.max(.185,9*k*px); dot(me[0],me[1],r,C2[5]); g.beginPath(); g.moveTo(me[0],me[1]); g.lineTo(me[0]+r*Math.cos(me[2]),me[1]+r*Math.sin(me[2])); g.stroke(); }
  if(stroke){ g.strokeStyle=C2[3]; g.lineWidth=2.5*px; g.lineCap=g.lineJoin='round'; g.beginPath(); stroke.forEach((q,i)=>g[i?'lineTo':'moveTo'](q[0],q[1])); g.stroke(); }
  if(ghost){ g.save(); g.translate(ghost[0],ghost[1]); g.rotate(ghost[2]); g.scale(px,px); g.fillStyle=C2[held?5:4]; g.strokeStyle=C2[2]; g.lineWidth=2; g.beginPath(); g.moveTo(22,0); g.lineTo(-9,11); g.lineTo(-9,-11); g.closePath(); g.stroke(); g.fill(); g.restore(); } }
function spotAt(e){ const b=mini.getBoundingClientRect(), v=fitMap(); return [(e.clientX-b.left-v.x)/v.s,(v.y-e.clientY+b.top)/v.s]; }
function free([x,y]){ const m=near&&Math.floor((x-near.ox)/near.R), n=near&&Math.floor((y-near.oy)/near.R); return !!near&&m>=0&&n>=0&&m<near.w&&n<near.h&&near.free[n*near.w+m]===1&&!near.occ[n*near.w+m]; }      // known floor, not a wall

