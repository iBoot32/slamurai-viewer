// 3D geometry and drawing
function upload(name,v){ if(!gl) return; const b=bufs[name]||(bufs[name]={b:gl.createBuffer()}); gl.bindBuffer(gl.ARRAY_BUFFER,b.b); gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(v),gl.DYNAMIC_DRAW); b.n=v.length/7; }
const vert=(o,p,c,a)=>o.push(p[0],p[1],p[2],c[0],c[1],c[2],a);
function quad(o,a,b,c,d,col,f,foot=f){ const k=[col[0]*f,col[1]*f,col[2]*f], l=[col[0]*foot,col[1]*foot,col[2]*foot]; for(const [p,q] of [[a,l],[b,l],[c,k],[a,l],[c,k],[d,k]]) vert(o,p,q,1); }     // foot = brightness of a and b
function strip(o,a,b,c,d,c1,a1,c2,a2){ vert(o,a,c1,a1); vert(o,b,c1,a1); vert(o,c,c2,a2); vert(o,a,c1,a1); vert(o,c,c2,a2); vert(o,d,c2,a2); }        // a b = one end, c d = the other
function box(o,x0,y0,x1,y1,z0,z1,col){
  quad(o,[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1],col,1); quad(o,[x0,y0,z0],[x1,y0,z0],[x1,y0,z1],[x0,y0,z1],col,.6); quad(o,[x0,y1,z0],[x1,y1,z0],[x1,y1,z1],[x0,y1,z1],col,.6);
  quad(o,[x0,y0,z0],[x0,y1,z0],[x0,y1,z1],[x0,y0,z1],col,.78); quad(o,[x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1],col,.78); }
function prism(o,n,r,z0,z1,col){ for(let i=0;i<n;i++){ const a=(i+.5)*2*Math.PI/n, b=a+2*Math.PI/n, p=[r*Math.cos(a),r*Math.sin(a)], q=[r*Math.cos(b),r*Math.sin(b)]; quad(o,[...p,z0],[...q,z0],[...q,z1],[...p,z1],col,.7+.2*Math.cos(a-.8)); quad(o,[0,0,z1],[...p,z1],[...q,z1],[0,0,z1],col,1); } }
let ringLow;
(()=>{ const o=[]; prism(o,8,.172,.03,.078,LOOK.shell); prism(o,40,.156,.078,.106,LOOK.deck); prism(o,20,.025,.106,.17,LOOK.shell); prism(o,28,.065,.17,.177,LOOK.shell);   // v17 sizes, as in the RViz model
  prism(o,28,.035,.177,.232,[.16,.16,.2]); box(o,.049,-.025,.119,.025,.112,.163,[.62,.64,.67]); box(o,-.054,.065,.054,.119,.112,.139,[.72,.15,.15]); box(o,-.118,-.085,-.105,.07,.141,.171,[.16,.16,.2]); 
  upload('robot',o); const n=[], blue=LOOK.nose, z=.108, floor=(r,h)=>{ const k=[]; for(let i=0;i<48;i++){ const a=i*Math.PI/24, b=a+Math.PI/24; strip(k,[r*Math.cos(a),r*Math.sin(a),h],[r*Math.cos(b),r*Math.sin(b),h],[(r+.008)*Math.cos(b),(r+.008)*Math.sin(b),h],[(r+.008)*Math.cos(a),(r+.008)*Math.sin(a),h],LOOK.nose,.9,LOOK.nose,.9); } vert(k,[r+.075,0,h],LOOK.nose,1); vert(k,[r+.022,.038,h],LOOK.nose,1); vert(k,[r+.022,-.038,h],LOOK.nose,1); upload('nose',k); }; ringLow=()=>floor(.182,.004); for(let i=0;i<48;i++){ const a=i*Math.PI/24, b=a+Math.PI/24; strip(n,[.144*Math.cos(a),.144*Math.sin(a),z],[.144*Math.cos(b),.144*Math.sin(b),z],[.156*Math.cos(b),.156*Math.sin(b),z],[.156*Math.cos(a),.156*Math.sin(a),z],blue,1,blue,1); }
  vert(n,[.225,0,z],blue,1); vert(n,[.172,.042,z],blue,1); vert(n,[.172,-.042,z],blue,1); upload('nose',n);      // the arrow is ahead of the body, so the lidar never hides it
  const h=[]; for(let i=0;i<40;i++){ const a=i*Math.PI/20, b=a+Math.PI/20, z=.004; strip(h,[.15*Math.cos(a),.15*Math.sin(a),z],[.15*Math.cos(b),.15*Math.sin(b),z],[.26*Math.cos(b),.26*Math.sin(b),z],[.26*Math.cos(a),.26*Math.sin(a),z],[0,0,0],.45,[0,0,0],0); } upload('shadow',h); })();
function buildWalls(m){                      // wall = map cells at 65 % or more; runs along x are merged
  const b=bytes(m.data), o=[], R=m.res, [ox,oy]=m.o, H=.35, col=LOOK.wall, sd=LOOK.side; let x0=m.w,y0=m.h,x1=0,y1=0; const occ=new Uint8Array(b.length); near={occ,free:Uint8Array.from(b,v=>v>=0&&v<65?1:0),g:new Uint8Array(b.length),w:m.w,h:m.h,R,ox,oy};
  for(let y=0;y<m.h;y++) for(let x=0;x<m.w;x++){ const v=b[y*m.w+x]; if(v>=0){ x0=Math.min(x0,x); x1=Math.max(x1,x+1); y0=Math.min(y0,y); y1=Math.max(y1,y+1); }
    if(v>=65){ occ[y*m.w+x]=1; for(let j=-2;j<3;j++) for(let i=-2;i<3;i++){ const X=x+i,Y=y+j; if(X>=0&&Y>=0&&X<m.w&&Y<m.h) near.g[Y*m.w+X]=1; } } }        // 2 cells = 0.10 m, the position error is up to 0.09 m
  const at=(x,y)=>x>=0&&y>=0&&x<m.w&&y<m.h&&occ[y*m.w+x]; for(let y=0;y<m.h;y++) for(let x=0;x<m.w;x++) if(!occ[y*m.w+x]&&((at(x-1,y)===1&&at(x+1,y)===1)||(at(x,y-1)===1&&at(x,y+1)===1))) occ[y*m.w+x]=2; for(let i=0;i<occ.length;i++) if(occ[i]===2) occ[i]=1;      // one-cell notches are filled, nothing is removed
  const X=x=>ox+x*R, Y=y=>oy+y*R, ao=[], rim=[], dark=[0,0,0], lite=LOOK.rim, foot=(a,b,nx,ny)=>{ const w=.14, e=.009; strip(ao,[...a,.0015],[...b,.0015],[b[0]+nx*w,b[1]+ny*w,.0015],[a[0]+nx*w,a[1]+ny*w,.0015],dark,.42,dark,0); strip(rim,[...a,H+.001],[...b,H+.001],[b[0]-nx*e,b[1]-ny*e,H+.001],[a[0]-nx*e,a[1]-ny*e,H+.001],lite,.75,lite,.2); };
  for(let y=0;y<m.h;y++) for(let x=0;x<m.w;x++) if(at(x,y)){ let e=x; while(at(e,y)) e++; quad(o,[X(x),Y(y),H],[X(e),Y(y),H],[X(e),Y(y+1),H],[X(x),Y(y+1),H],col,1); x=e; }
  for(const d of [0,1]) for(let y=0;y<m.h;y++) for(let x=0;x<m.w;x++){ const side=i=>at(i,y)&&!at(i,y+(d?1:-1)); if(side(x)){ let e=x; while(side(e)) e++; const v=Y(y+d); quad(o,[X(x),v,0],[X(e),v,0],[X(e),v,H],[X(x),v,H],col,sd[0],sd[1]); foot([X(x),v],[X(e),v],0,d?1:-1); x=e; } }
  for(const d of [0,1]) for(let x=0;x<m.w;x++) for(let y=0;y<m.h;y++){ const side=j=>at(x,j)&&!at(x+(d?1:-1),j); if(side(y)){ let e=y; while(side(e)) e++; const v=X(x+d); quad(o,[v,Y(y),0],[v,Y(e),0],[v,Y(e),H],[v,Y(y),H],col,sd[2],sd[3]); foot([v,Y(y)],[v,Y(e)],d?1:-1,0); y=e; } }
  if(x1>x0){ bounds=[ox+x0*R,oy+y0*R,ox+x1*R,oy+y1*R]; const f=[]; quad(f,[bounds[0],bounds[1],0],[bounds[2],bounds[1],0],[bounds[2],bounds[3],0],[bounds[0],bounds[3],0],LOOK.floor,1); upload('floor',f); }
  if(!fresh&&bufs.walls){ if(grow>=1||!bufs.was){ const k=bufs.was; bufs.was=bufs.walls; if(k) bufs.walls=k; else delete bufs.walls; } } else delete bufs.was;
  { const E=[], c=[1,.72,.25], unk=(x,y)=>x<0||y<0||x>=m.w||y>=m.h||(!near.free[y*m.w+x]&&!occ[y*m.w+x]);      // edges of the unscanned: a soft curtain where open floor meets unknown
    for(let y=0;y<m.h;y++) for(let x=0;x<m.w;x++) if(near.free[y*m.w+x]&&!occ[y*m.w+x]) for(const [i,j] of [[1,0],[-1,0],[0,1],[0,-1]]) if(unk(x+i,y+j)){ const cx=X(x+.5+i*.5), cy=Y(y+.5+j*.5), tx=Math.abs(j)*R/2, ty=Math.abs(i)*R/2, a=[cx-tx,cy-ty], b=[cx+tx,cy+ty]; strip(E,[...a,0],[...b,0],[...b,.3],[...a,.3],c,.75,c,0); }
    upload('edges',E); }
  upload('walls',o); upload('ao',ao); upload('rim',rim); grow=0; fresh=false; const G=[], line=LOOK.grid, ga=LOOK.gridA; if(bounds){ const [a,b,c,d]=bounds, w=.006, z=.002; for(let x=Math.ceil(a);x<=c;x++) strip(G,[x-w,b,z],[x+w,b,z],[x+w,d,z],[x-w,d,z],line,ga,line,ga); for(let y=Math.ceil(b);y<=d;y++) strip(G,[a,y-w,z],[a,y+w,z],[c,y+w,z],[c,y-w,z],line,ga,line,ga); upload('grid',G); }      // 1 m floor lines, for scale and motion
}
const LOW=.1;                                // m, height of things that are not on the map
function blocks(o){                          // low see-through shapes with one bright edge around each, like the path bar. One-cell gaps and corner-only contacts are filled, so hits of one object join
  const H=new Map(), K=(u,v)=>(u+5000)*1e4+v+5000, high=(u,v)=>H.get(K(u,v))||0; for(const c of cells.values()) if(c.h>.01) H.set(K(Math.round(c.x/.05),Math.round(c.y/.05)),LOW*c.h*c.h*(3-2*c.h));
  const add=[], fill=(u,v,h)=>{ if(h>0&&!high(u,v)) add.push([K(u,v),h]); };
  for(const k of H.keys()){ const u=Math.floor(k/1e4)-5000, v=k%1e4-5000, h=high(u,v); fill(u+1,v,Math.min(h,high(u+2,v))); fill(u,v+1,Math.min(h,high(u,v+2))); for(const s of [1,-1]) if(!high(u,v+s)) fill(u+1,v,Math.min(h,high(u+1,v+s))); }
  for(const [k,h] of add) H.set(k,Math.max(h,H.get(k)||0));
  for(const [k,h] of H){ const u=Math.floor(k/1e4)-5000, v=k%1e4-5000, x=u*.05, y=v*.05, X=x+.05, Y=y+.05; if(h<.001) continue;
    const col=mix(LOOK.cell,[1,.25,.2],closeness(Math.hypot(x+.025-me[0],y+.025-me[1]))), lite=mix(col,[1,1,1],.25), A=h/LOW; strip(o,[x,y,h],[X,y,h],[X,Y,h],[x,Y,h],col,.5*A,col,.5*A);
    for(const [i,j,a,b] of [[0,-1,[x,y],[X,y]],[0,1,[x,Y],[X,Y]],[-1,0,[x,y],[x,Y]],[1,0,[X,y],[X,Y]]]){ const z=high(u+i,v+j), I=i*.008, J=j*.008, f=q=>A*(.12+.3*q/LOW); if(z>=h) continue;
      strip(o,[...a,z],[...b,z],[...b,h],[...a,h],col,f(z),col,f(h)); if(z<.3*h) strip(o,[...a,h],[...b,h],[b[0]-I,b[1]-J,h],[a[0]-I,a[1]-J,h],lite,.7*A,lite,.7*A); } } }
let air=1;                                   // camera distance: 0.9 in tight spots, 1.15 in open space. 0.73 and 1.95 m = middle lidar range in the tightest and most open 10 % of the recording
let grow=1, avg=+localStorage.pace||.22;      // m/s, 0.22 = middle of the 0.18 to 0.27 measured per goal
const spin=[0,0,0,0]; let rolled=null;        // four omni wheels at 45, 135, 225, 315 degrees, 60 mm. Drawn 15 mm further out than on the robot and under a shorter skirt, so they can be seen
let model=false, turn=0, turnAt=0;                             // the v17 CAD with baked matte light (robot.bin). The drawn shapes above stay until it is there
fetch('/js/robot.bin').then(r=>r.ok?r.arrayBuffer():Promise.reject()).then(b=>{ const n=new Uint32Array(b,0,7), N=n.reduce((a,c)=>a+c), p=new Int16Array(b,28,3*N), c=new Uint8Array(b,28+6*N,4*N); let k=0;
  ['robot','skirt','w0','w1','w2','w3','rotor'].forEach((name,g)=>{ const o=new Float32Array(7*n[g]); for(let i=0;i<n[g];i++,k++){ for(let j=0;j<3;j++) o[7*i+j]=p[3*k+j]/1e4; for(let j=0;j<4;j++) o[7*i+3+j]=c[4*k+j]/255; } upload(name,o); }); model=true; ringLow(); },()=>{});
(()=>{ const o=[], col=[.2,1,.5], S0=[.161,-.01,.165];      // camera glow: a soft spot and three very short rays
  for(let i=0;i<24;i++){ const rim=t=>[.162,-.01+.06*Math.cos(t*Math.PI/12),.165+.026*Math.sin(t*Math.PI/12)]; vert(o,[.162,-.01,.165],col,.2); vert(o,rim(i),col,0); vert(o,rim(i+1),col,0); }
  // a ray: two crossed ribbons, az = turn to the side, len m, w0 w1 = width at start and end, a0 = strength
  const ray=(az,el,len,w0,w1,a0)=>{ const d=[Math.cos(el)*Math.cos(az),Math.cos(el)*Math.sin(az),Math.sin(el)], side=[-Math.sin(az),Math.cos(az),0], up=[-Math.sin(el)*Math.cos(az),-Math.sin(el)*Math.sin(az),Math.cos(el)], N=8;
    const P=(t,n,w)=>[S0[0]+d[0]*len*t+n[0]*w, S0[1]+d[1]*len*t+n[1]*w, S0[2]+d[2]*len*t+n[2]*w];
    for(const [n,q] of [[side,.55],[up,1]]) for(let i=0;i<N;i++){ const t=i/N, v=(i+1)/N, W=t=>(w0+(w1-w0)*t)/2, A=t=>a0*q*(1-t)**1.6;
      for(const g of [1,-1]){ vert(o,P(t,n,0),col,A(t)); vert(o,P(t,n,g*W(t)),col,0); vert(o,P(v,n,g*W(v)),col,0); vert(o,P(t,n,0),col,A(t)); vert(o,P(v,n,g*W(v)),col,0); vert(o,P(v,n,0),col,A(v)); } } };
  ray(0,0,.11,.012,.03,.3); ray(-.4,.03,.08,.008,.034,.2); ray(.4,.03,.08,.008,.034,.2);
  upload('camglow',o); })();
function robot(M,body){                      // the skirt is see-through, so the wheels show as they turn
  if(!model){ put('wheels',body,0); put('robot',body,0); return; }
  put('robot',body,0); for(let i=0;i<4;i++){ const w=(i+.5)*Math.PI/2, C=Math.cos(w), Z=Math.sin(w), c=Math.cos(-spin[i]), s=Math.sin(-spin[i]), t=1-c, x=C<0?-.0943:.0943, y=Z<0?-.0943:.0943;
    put('w'+i,mul(body,[t*C*C+c,t*C*Z,-s*Z,0, t*C*Z,t*Z*Z+c,s*C,0, s*Z,-s*C,c,0, x,y,.03,1]),0); }      // turn about the axle, then move to the wheel
  const at=performance.now(), sweep=S.scan?Math.min(at-turnAt,40)/1000*2*Math.PI*7.3:0; turn=(turn+sweep)%(2*Math.PI); turnAt=at;      // the lidar head at its true 7.3 turns a second
  put('rotor',body,0); put('skin',body,0); gl.depthMask(false);      // a smooth side wall, and on it the two windows smeared over what they passed since the last frame
  { const o=[], at=(a,z)=>[.0357*Math.cos(a),.0357*Math.sin(a),z], glass=[.22,.42,.7];
    for(const [from,wide,peak] of [[0,.55,.75],[1.4,.34,.55]]){ const len=wide+sweep, n=16, alpha=u=>peak*Math.min(1,wide/len*1.6)*Math.sin(Math.PI*Math.pow(u,.8));
      for(let i=0;i<n;i++){ const a=turn+from-len*(i/n), b=turn+from-len*((i+1)/n), A=alpha(i/n), B=alpha((i+1)/n); strip(o,at(a,.2175),at(a,.2255),at(b,.2255),at(b,.2175),glass,A,glass,B); } }
    upload('smear',o); put('smear',body,0); }
  if(seeing()){ gl.blendFunc(gl.SRC_ALPHA,gl.ONE); put('camglow',body,0); gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA,gl.ONE,gl.ONE_MINUS_SRC_ALPHA); }      // the camera is on
  gl.depthMask(true);
  gl.depthMask(false); put('skirt',body,0); gl.depthMask(true); }
function wheels(){
  const q=rolled||me, dx=me[0]-q[0], dy=me[1]-q[1], c=Math.cos(me[2]), s=Math.sin(me[2]), fx=c*dx+s*dy, fy=c*dy-s*dx, da=wrap(me[2]-q[2]), o=[], R=.0297, N=16; rolled=[...me];
  for(let i=0;i<4;i++){ const w=(i+.5)*Math.PI/2, C=Math.cos(w), Z=Math.sin(w); spin[i]=(spin[i]+(fy*C-fx*Z+.133*da)/R)%(2*Math.PI);       // roll = way along the wheel / radius
    const pt=(r,u,a)=>[C*r-Z*u*Math.sin(a),Z*r+C*u*Math.sin(a),R+u*Math.cos(a)];
    for(let j=0;j<N;j++){ const a=spin[i]+j*2*Math.PI/N, b=a+2*Math.PI/N, tread=j%2?[.2,.21,.25]:[.5,.53,.58], side=j%4<2?[.72,.75,.8]:[.24,.25,.29];
      quad(o,pt(.135,R,a),pt(.161,R,a),pt(.161,R,b),pt(.135,R,b),tread,1); quad(o,pt(.161,.022,a),pt(.161,.022,b),pt(.161,R,b),pt(.161,R,a),tread,.85); quad(o,pt(.161,0,a),pt(.161,0,b),pt(.161,.022,b),pt(.161,.022,a),side,.95); } }
  upload('wheels',o); }
function band(o,p,col,alpha){                // a wide bar along points, the robot's width, brightness from alpha(way, length, point). An edge point never steps back, so a tight bend has no overlap
  const w=HULL, soft=.012, d=[0]; for(let i=1;i<p.length;i++) d.push(d[i-1]+Math.hypot(p[i][0]-p[i-1][0],p[i][1]-p[i-1][1])); const L=d[d.length-1]||0; if(L<.05) return;
  const at=s=>{ s=clamp(s,0,L); let j=0; while(j<d.length-2&&d[j+1]<s) j++; return mix(p[j],p[j+1],clamp((s-d[j])/Math.max(d[j+1]-d[j],1e-6),0,1)); };
  let e0=null; const n=Math.ceil(L/.03); for(let i=0;i<=n;i++){ const s=L*i/n, q=at(s), a=at(s-w-.02), b=at(s+w+.02), l=Math.hypot(b[0]-a[0],b[1]-a[1])||1, x=(b[0]-a[0])/l, y=(b[1]-a[1])/l, A=alpha(s,L,q);
    let e=[w+soft,w,-w,-w-soft].map(k=>[q[0]-y*k,q[1]+x*k,.008]); if(e0) e=e.map((v,k)=>(v[0]-e0[0][k][0])*x+(v[1]-e0[0][k][1])*y<0?e0[0][k]:v);
    if(e0){ const [f,B]=e0; strip(o,f[1],f[2],e[2],e[1],col,B,col,A); for(const [m,r] of [[1,0],[2,3]]){ vert(o,f[m],col,B); vert(o,f[r],col,0); vert(o,e[r],col,0); vert(o,f[m],col,B); vert(o,e[r],col,0); vert(o,e[m],col,A); } } e0=[e,A]; } }
// tightness: room left beside the body along the path, m = distance to the nearest wall - HULL
function room(x,y){ if(!near) return 1; const R=near.R, u=Math.floor((x-near.ox)/R), v=Math.floor((y-near.oy)/R), n=Math.ceil((HULL+.3)/R); let m=1;
  for(let j=-n;j<=n;j++) for(let i=-n;i<=n;i++){ const X=u+i, Y=v+j; if(X<0||Y<0||X>=near.w||Y>=near.h||!near.occ[Y*near.w+X]) continue; const dx=x-clamp(x,near.ox+X*R,near.ox+(X+1)*R), dy=y-clamp(y,near.oy+Y*R,near.oy+(Y+1)*R); m=Math.min(m,Math.hypot(dx,dy)); } return m-HULL; }
const tcol=c=>{ const k=clamp((c-.02)/.2,0,1); return k<.5?mix([1,.23,.2],[1,.8,.2],k*2):mix([1,.8,.2],[.25,.95,.55],k*2-1); };
function tight(o,p,A){ if(p.length<2||A<.02) return; const d=[0]; for(let i=1;i<p.length;i++) d.push(d[i-1]+Math.hypot(p[i][0]-p[i-1][0],p[i][1]-p[i-1][1])); const L=d[d.length-1]; if(L<.3) return;
  const at=s=>{ let j=0; while(j<d.length-2&&d[j+1]<s) j++; return mix(p[j],p[j+1],clamp((s-d[j])/Math.max(d[j+1]-d[j],1e-6),0,1)); }, N=Math.ceil(L/.03), P=[];
  for(let i=0;i<=N;i++){ const s=L*i/N, q=at(s), a=at(Math.max(0,s-.19)), b=at(Math.min(L,s+.19)), l=Math.hypot(b[0]-a[0],b[1]-a[1])||1; P.push({s,q,nx:-(b[1]-a[1])/l,ny:(b[0]-a[0])/l}); }
  for(const e of [1,-1]){ let last=null; for(const g of P){ const off=e*(HULL+.004), x=g.q[0]+g.nx*off, y=g.q[1]+g.ny*off;
      const c=room(g.q[0]+g.nx*e*.08,g.q[1]+g.ny*e*.08)+.08;      // each edge = the room on its own side: look .08 toward it, add it back
      const fade=A*clamp((g.s-.14)/.2,0,1)*clamp((L-g.s)/.15,0,1), col=tcol(c);
      const v={x,y,nx:g.nx,ny:g.ny,col,fade};
      if(last) for(const [w0,w1,a0,a1,white] of [[-.016,-.004,0,.3,0],[-.004,0,.95,1,.25],[0,.004,1,.95,.25],[.004,.016,.3,0,0]]){
        const pt=(h,w)=>[h.x+h.nx*w,h.y+h.ny*w,.009], cc=h=>mix(h.col,[1,1,1],white);
        const c1=cc(last), c2=cc(v), A0=last.fade, B0=v.fade, P1=pt(last,w0), P2=pt(last,w1), P3=pt(v,w1), P4=pt(v,w0);
        vert(o,P1,c1,a0*A0); vert(o,P2,c1,a1*A0); vert(o,P3,c2,a1*B0); vert(o,P1,c1,a0*A0); vert(o,P3,c2,a1*B0); vert(o,P4,c2,a0*B0); }
      last=v; } } }
// drive preview: where the stick takes the robot in 3 s. Held back by walls as bridge.py does it. Eased, so it fades and bends smoothly
const PV={a:0,x:0,y:0,w:0,t:0,p:Array.from({length:31},()=>[0,0,0])};      // p: x y from the robot, held back 0..1
function preview(o,t){
  const dt=Math.min(t-PV.t,.1); PV.t=t; let x=D.x+kx, y=D.y+ky; const w=D.w+kw, l=Math.max(1,Math.hypot(x,y)); x/=l; y/=l; const on=me&&(x||y)&&!busy&&mode;
  PV.a+=((on?1:0)-PV.a)*ease(dt,on?.12:.2); if(on){ const k=PV.a<.05?1:ease(dt,.1); PV.x+=(x-PV.x)*k; PV.y+=(y-PV.y)*k; PV.w+=(w-PV.w)*k; }      // let go: the last shape stays while it fades
  if(PV.a<.01||!me) return;
  const near1=line.filter(q=>Math.hypot(q[0]-me[0],q[1]-me[1])<1.3); let X=me[0], Y=me[1], held=0;
  for(let i=1;i<31;i++){ const h=me[2]+PV.w*WMAX*i*.1, c=Math.cos(h), s=Math.sin(h); let vx=(c*PV.x-s*PV.y)*VMAX*.1, vy=(s*PV.x+c*PV.y)*VMAX*.1;
    let nx=0, ny=0, dmin=9; for(const p of near1){ const d=Math.hypot(p[0]-X,p[1]-Y), k=HULL+.07-d; if(k>0&&d>.01){ nx+=k*(p[0]-X)/d; ny+=k*(p[1]-Y)/d; dmin=Math.min(dmin,d); } }      // all near points together: one smooth wall direction
    { const l=Math.hypot(nx,ny)||1, into=(vx*nx+vy*ny)/l, k=clamp((HULL+.06-dmin)/.04,0,1); if(into>0&&k>0){ vx-=k*into*nx/l; vy-=k*into*ny/l; held=Math.max(held,k); } }
    X+=vx; Y+=vy; const p=PV.p[i], k=ease(dt,.08); p[0]+=(X-me[0]-p[0])*k; p[1]+=(Y-me[1]-p[1])*k; p[2]+=(held-p[2])*k; }
  let m=PV.p; for(let k=0;k<6;k++) m=m.map((v,i)=>i&&i<m.length-1?[(m[i-1][0]+2*v[0]+m[i+1][0])/4,(m[i-1][1]+2*v[1]+m[i+1][1])/4,v[2]]:v);     // rounded, so the edges have no kinks
  for(const side of [HULL,-HULL]){ let last=null; const N=m.length, e=m[N-1];      // two edges, the robot's width, so it shows whether the robot fits
    for(let i=0;i<N;i++){ const p=m[i], a=m[Math.max(0,i-4)], b=m[Math.min(N-1,i+4)], l=Math.hypot(b[0]-a[0],b[1]-a[1]); if(l<.004) continue;
      const nx=-(b[1]-a[1])/l, ny=(b[0]-a[0])/l, x=p[0]+nx*side, y=p[1]+ny*side; if(Math.hypot(x,y)<HULL-.002||x*e[0]+y*e[1]<-.02){ last=null; continue; }      // not on the body, not behind it
      const g={x:me[0]+x,y:me[1]+y,nx,ny,c:mix(LOOK.nose,[1,.66,.2],p[2]),f:PV.a*clamp((N-1-i)/18,0,1)};      // fades out over the far 60 %
      if(last) for(const [w0,w1,a0,a1,wh] of [[-.022,-.005,0,.3,0],[-.005,0,.95,1,.3],[0,.005,1,.95,.3],[.005,.022,.3,0,0]]){ const P=(q,k)=>[q.x+q.nx*k,q.y+q.ny*k,.012], c1=mix(last.c,[1,1,1],wh), c2=mix(g.c,[1,1,1],wh), P1=P(last,w0), P3=P(g,w1);
        vert(o,P1,c1,a0*last.f); vert(o,P(last,w1),c1,a1*last.f); vert(o,P3,c2,a1*g.f); vert(o,P1,c1,a0*last.f); vert(o,P3,c2,a1*g.f); vert(o,P(g,w0),c2,a0*g.f); }
      last=g; } } }
function scene(t){                           // everything that changes each frame
  wheels(); let o=[]; blocks(o); upload('cells',o);
  o=[]; const thin=(pts,k)=>{ for(let i=1;i<pts.length;i++){ const a=pts[i-1], b=pts[i]; if(Math.hypot(a[0]-b[0],a[1]-b[1])>.15) continue; const f=q=>{ const r=Math.hypot(q[0]-me[0],q[1]-me[1]), l=closeness(r); return [mix(LOOK.line,heat(l),Math.min(1,l*2)),.85*k*q[2]*clamp((2.4-r)/1.2,0,1)]; }; const [c1,a1]=f(a), [c2,a2]=f(b); if(a1+a2<.02) continue; strip(o,[a[0],a[1],.01],[a[0],a[1],.035],[b[0],b[1],.035],[b[0],b[1],.01],c1,a1,c2,a2); } };
  thin(old,1-blend); thin(shown(),1); upload('line',o);
  o=[]; for(let i=0;i<BN;i++){ const j=(i+1)%BN, g=glow[i], h=glow[j]; if(g+h<.02) continue; const A=(i+.5)*2*Math.PI/BN, B=A+2*Math.PI/BN, z=.012, pt=(a,r)=>[me[0]+r*Math.cos(a),me[1]+r*Math.sin(a),z], c1=heat(g), c2=heat(h), rim=.165, m1=rim+.05+.05*g, m2=rim+.05+.05*h, e1=rim+.1+.28*g, e2=rim+.1+.28*h;
    const q=(r1,r2,r3,r4,x,y)=>{ vert(o,pt(A,r1),c1,g*x); vert(o,pt(B,r2),c2,h*x); vert(o,pt(B,r4),c2,h*y); vert(o,pt(A,r1),c1,g*x); vert(o,pt(B,r4),c2,h*y); vert(o,pt(A,r3),c1,g*y); }; q(rim,rim,m1,m2,.95,.5); q(m1,m2,e1,e2,.5,0); } upload('glow',o);
  o=[]; const w=been.map(q=>q); if(w.length) w.push([me[0],me[1],t]); band(o,trailLine(w),LOOK.been,(s,L,q)=>.3*clamp(1-(t-q[2])/KEEP,0,1)); upload('been',o);
  o=[]; const z=.008; for(const [p,A,show] of [[gone,goneA,1],[ahead(),pathA,reveal]]) if(A>.02) band(o,p,mix(LOOK.path,LOOK.cell,waitK),(s,L)=>A*clamp((s-.1)/.2,0,1)*(.34+.4*Math.exp(-s/1.5))*(show<1?clamp((show*(L+.4)-s)/.4,0,1):1));
  tight(o,ahead(),pathA*reveal); upload('path',o); o=[];
  for(const g of marks()){ const wait=want&&g===mark[mark.length-1], k=calm?0:.02*Math.sin(t*3), v=hue(g,t), S1=.6+.4*g.k, ring=(r0,r1,a0,a1)=>{ for(let i=0;i<40;i++){ const a=i*Math.PI/20, b=a+Math.PI/20, pt=(r,w)=>[g.x+r*Math.cos(w),g.y+r*Math.sin(w),z+.002]; strip(o,pt(r0,a),pt(r0,b),pt(r1,b),pt(r1,a),v,a0*g.k,v,a1*g.k); } };
    ring((.15+k)*S1,(.185+k)*S1,.9,.9); ring(0,(.15+k)*S1,.05,.3); if(wait){ const w=calm?.5:(t-g.t)/1.1%1; ring(.185+.3*w,.21+.3*w,.8*(1-w),.8*(1-w)); } }
  for(const q of later) for(let i=0;i<40;i++){ const a=i*Math.PI/20, b=a+Math.PI/20, pt=(r,w)=>[q.x+r*Math.cos(w),q.y+r*Math.sin(w),z+.002]; strip(o,pt(.15,a),pt(.15,b),pt(.185,b),pt(.185,a),LOOK.goal,.55*q.k,LOOK.goal,.55*q.k); }      // waiting stops: the same ring, dimmer, no light
  if(held&&ghost){ const [x,y,a]=ghost, c=Math.cos(a), s=Math.sin(a), v=LOOK.nose, pt=(f,l)=>[x+f*c-l*s,y+f*s+l*c,z+.004]; for(let i=0;i<40;i++){ const p=i*Math.PI/20, q=p+Math.PI/20, at=(r,w)=>pt(r*Math.cos(w),r*Math.sin(w)); strip(o,at(.15,p),at(.15,q),at(.18,q),at(.18,p),v,.95,v,.95); }
    strip(o,pt(0,-.025),pt(0,.025),pt(.3,.025),pt(.3,-.025),v,.95,v,.95); vert(o,pt(.48,0),v,.95); vert(o,pt(.3,.09),v,.95); vert(o,pt(.3,-.09),v,.95); }      // robot size
  for(const [x0,y0,x1,y1] of S.boxes){ const c=[.9,.35,.3], z=.003, e=.012, q=(a,b,d,f,al)=>strip(o,[a,b,z],[d,b,z],[d,f,z],[a,f,z],c,al,c,al); q(x0,y0,x1,y1,.2); q(x0,y0,x1,y0+e,.8); q(x0,y1-e,x1,y1,.8); q(x0,y0,x0+e,y1,.8); q(x1-e,y0,x1,y1,.8); }      // no-go areas
  upload('goal',o); o=[]; preview(o,t); upload('drive',o);
}
const hue=(m,t)=>m.ok?mix(LOOK.goal,LOOK.path,clamp((t-m.ok)/.3,0,1)):LOOK.goal;
const marks=()=>ghost&&!held?[...mark,{x:ghost[0],y:ghost[1],k:1}]:mark;      // the goal, and the place under the finger
function beam(t){ const o=[]; for(const m of marks()){ const g=[m.x,m.y], v=hue(m,t), R=.13, H=.5; for(let i=0;i<32;i++){ const a=i*Math.PI/16, b=a+Math.PI/16, p=[g[0]+R*Math.cos(a),g[1]+R*Math.sin(a)], q=[g[0]+R*Math.cos(b),g[1]+R*Math.sin(b)]; strip(o,[...p,.01],[...q,.01],[...q,H],[...p,H],v,(calm?.2:.2+.04*Math.sin(t*3))*m.k,v,0); } } upload('beam',o); }
function mul(a,b){ const o=new Float32Array(16); for(let c=0;c<4;c++) for(let r=0;r<4;r++){ let t=0; for(let i=0;i<4;i++) t+=a[i*4+r]*b[c*4+i]; o[c*4+r]=t; } return o; }
function put(k,m,fade,al=1){ const b=bufs[k]; if(!b||!b.n) return; gl.uniformMatrix4fv(U.m,false,m); gl.uniform1f(U.n,fade); gl.uniform1f(U.o,al); gl.bindBuffer(gl.ARRAY_BUFFER,b.b); gl.vertexAttribPointer(U.p,3,gl.FLOAT,false,28,0); gl.vertexAttribPointer(U.c,4,gl.FLOAT,false,28,12); gl.drawArrays(gl.TRIANGLES,0,b.n); }
const FP={a:0,t:0};                          // first person: the view leans toward where the robot goes
function lean(t){
  const dt=Math.min(t-FP.t,.1); FP.t=t; let side=D.y+ky, turn=D.w+kw;
  if(!(D.x+kx||side||turn)&&trail.length>6){ const a=trail[trail.length-6], b=trail[trail.length-1], T=Math.max(b[0]-a[0],.1); side=(Math.cos(me[2])*(b[2]-a[2])-Math.sin(me[2])*(b[1]-a[1]))/T/VMAX; turn=wrap(b[3]-a[3])/T/WMAX; }      // Nav2 drives: from the motion
  FP.a+=(clamp(.55*side+.3*turn,-.6,.6)-FP.a)*ease(dt,.25); return me[2]+FP.a; }
function draw3d(t){
  const w=Math.round(game.clientWidth*DPR), h=Math.round(game.clientHeight*DPR); if(game.width!==w||game.height!==h){ game.width=w; game.height=h; } gl.viewport(0,0,w,h); gl.clearColor(...BG,1); gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT); if(!me||cam===null) return;
  if(eyes&&seeing()){ scene(t); beam(t); return drawEyes(w,h); }
  const look0=cam+orb.a, cy=Math.cos(look0), sy=Math.sin(look0), el=orb.e, D=1.17*orb.z*air, X=focus[0], Y=focus[1], F=.5, eye=[X-D*Math.cos(el)*cy,Y-D*Math.cos(el)*sy,D*Math.sin(el)], at=[X+F*cy,Y+F*sy,.05];
  const hd=fps?lean(t):0;
  if(fps){ eye[0]=me[0]+.155*Math.cos(me[2]); eye[1]=me[1]+.155*Math.sin(me[2]); eye[2]=.28; at[0]=eye[0]+Math.cos(hd); at[1]=eye[1]+Math.sin(hd); at[2]=.1; }
  const cy2=fps?Math.cos(hd):cy, sy2=fps?Math.sin(hd):sy;
  let f=[at[0]-eye[0],at[1]-eye[1],at[2]-eye[2]]; const L=Math.hypot(...f); f=f.map(v=>v/L); const r=[sy2,-cy2,0], u=[r[1]*f[2]-r[2]*f[1],r[2]*f[0]-r[0]*f[2],r[0]*f[1]-r[1]*f[0]], d=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
  const look=[r[0],u[0],-f[0],0,r[1],u[1],-f[1],0,r[2],u[2],-f[2],0,-d(r,eye),-d(u,eye),d(f,eye),1], tn=1/Math.tan(fps?.75:.55), n=.05, z=90, P=[tn*h/w,0,0,0,0,tn,0,0,0,0,(z+n)/(n-z),-1,0,0,2*z*n/(n-z),0], M=mul(P,look), c=Math.cos(me[2]), s=Math.sin(me[2]), body=mul(M,[c,s,0,0,-s,c,0,0,0,0,1,0,me[0],me[1],0,1]);
  view={eye,f,r,u,tn}; gl.uniform1f(U.g,Math.max(1,orb.z)); scene(t); beam(t); const W=M.slice(), px=2*D/(tn*game.clientHeight); for(let i=8;i<12;i++) W[i]*=1-Math.pow(1-grow,3);
  const solid=(k,m)=>{ gl.colorMask(false,false,false,false); put(k,m,1); gl.colorMask(true,true,true,true); put(k,m,1); };      // depth first: see-through walls show no inner faces
  put('floor',M,0); gl.depthMask(false); put('grid',M,0); put('ao',W,0); put('been',M,0); if(!fps) put('shadow',body,0); put('path',M,0); put('goal',M,0); put('drive',M,0); if(mode==='scan') put('edges',M,0); gl.depthMask(true);
  if(!fps) robot(M,body); solid('cells',M); if(grow<1) solid('was',M); solid('walls',W); gl.depthMask(false); put('rim',W,1); put('missed',M,0); gl.depthMask(true); drawFilm(M,eye,Math.max(1,orb.z)); gl.depthMask(false); put('beam',M,0); gl.depthMask(true);
  gl.depthMask(false); gl.disable(gl.DEPTH_TEST); put('glow',M,0); put('line',M,0); gl.enable(gl.DEPTH_TEST); gl.depthMask(true);
  if(fps) return;
  gl.clear(gl.DEPTH_BUFFER_BIT); const big=body.slice(); for(let i=0;i<8;i++) big[i]*=Math.max(1,13*px/.156); if(model) put('nose',big,0); robot(M,body); if(!model) put('nose',big,0);      // the robot is never hidden, and its blue outline and arrow are never smaller than 13 px
}

