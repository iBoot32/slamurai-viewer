// depth camera as a surface in the 3D view
// ---- what the camera sees: the depth picture as a surface at its place on the map, painted with the colour picture
let watch=false, seenT=-9, eyes=false; const film={n:0}; let stepView=true;      // stepView: the camera view moves from picture to picture, one picture behind. false: it moves with the robot, the picture slides      // eyes: the camera picture fills the screen
const setEyes=v=>{ eyes=v; document.body.classList.toggle('eyes',v); $('seen').setAttribute('aria-label',v?'Back to the map':'Camera view'); };
function surface(m){                         // x, y, z on the map, u, v in the picture, 1 = the lidar misses it. Three corners per triangle
  const raw=bytes(m.z), G=new Uint16Array(raw.buffer), {gw,gh,g,T}=m, [fx,fy,cx,cy]=m.K, c=Math.cos(m.p[2]), s=Math.sin(m.p[2]), P=[], o=[], tris=[];
  for(let j=0;j<gh;j++) for(let i=0;i<gw;i++){ const z=G[j*gw+i]/1000, u=(i+.5)*g, v=(j+.5)*g; if(!(z>.2)){ P.push(null); continue; }      // m: no far limit, everything the camera measures is shown (past 5 m it is off by 10 cm and more)
    const a=(u-cx)/fx*z, b=(v-cy)/fy*z, q=[0,4,8].map(k=>T[k]*a+T[k+1]*b+T[k+2]*z+T[k+3]); P.push([m.p[0]+c*q[0]-s*q[1],m.p[1]+s*q[0]+c*q[1],q[2],u/m.w,v/m.h,1/z]); }
  // 1/z changes evenly along a flat surface. Per grid step: floor g/(fy*camera height), a wall 0.3 m beside the camera g/(fx*0.3). A larger step is the edge of an object: leave a gap
  const wall=g/(fx*.3), floor=1.3*g/(fy*T[11]), same=(a,b)=>Math.abs(a[5]-b[5])<(a[2]<.06&&b[2]<.06?floor:wall), tri=(a,b,d)=>{ if(a&&b&&d&&same(a,b)&&same(b,d)&&same(a,d)) tris.push(a,b,d); };
  for(let j=0;j+1<gh;j++) for(let i=0;i+1<gw;i++){ const k=j*gw+i, a=P[k], b=P[k+1], d=P[k+gw], e=P[k+gw+1]; tri(a,b,d); tri(b,e,d); }
  const firm=P.filter((q,k)=>q&&[k%gw?P[k-1]:0,(k+1)%gw?P[k+1]:0,P[k-gw],P[k+gw]].some(n=>n&&same(q,n)));      // a point with no neighbour at its depth is noise. A thin rung has neighbours along it
  look4(firm,m,P); for(const k of tris) o.push(k[0],k[1],k[2],k[3],k[4],k[6]&&missed.get(cellOf(k))?.n>=3?1:0);
  return o; }
// what the robot can hit and the lidar misses: higher than 2 cm (the body is 3 cm above the floor), lower than 25 cm (the lidar's top is at 23), not at a wall of the map and not at a lidar hit
const missed=new Map(), cellOf=q=>Math.floor(q[0]/.05)*1e5+Math.floor(q[1]/.05);
function look4(pts,m,P){                     // a 5 cm cell counts after three pictures, and goes when the camera sees past it
  const {p,T,K,g,gw,gh}=m, c0=Math.cos(p[2]), s0=Math.sin(p[2]), hit=new Set(), now1=new Map(), t1=Math.tan(Math.PI/180); for(const l of line) for(let i=-1;i<2;i++) for(let j=-1;j<2;j++) hit.add(cellOf([l[0]+i*.05,l[1]+j*.05]));
  for(const q of pts){ const far=1/q[5]; q[6]=false; if(far>2.5) continue;                           // m: further away one cell gets less than one depth value
    const k=cellOf(q), c=now1.get(k)||{n:0,lo:9,hi:0,x:Math.floor(q[0]/.05)*.05,y:Math.floor(q[1]/.05)*.05}; now1.set(k,c); if(q[2]<.02+far*t1||q[2]>.25) continue;      // the camera may be tilted by 1 degree
    const u=near?Math.floor((q[0]-near.ox)/near.R):-1, v=near?Math.floor((q[1]-near.oy)/near.R):-1; if(hit.has(k)||(near&&[-1,0,1].some(i=>[-1,0,1].some(j=>u+i>=0&&u+i<near.w&&near.occ[(v+j)*near.w+u+i])))) continue;
    q[6]=true; c.n++; c.lo=Math.min(c.lo,q[2]); c.hi=Math.max(c.hi,q[2]); }
  for(const [k,c] of now1){ const o=missed.get(k); if(!c.n) continue; if(o){ o.n=Math.min(o.n+1,6); o.lo=Math.min(o.lo,c.lo); o.hi=Math.max(o.hi,c.hi); } else missed.set(k,{...c,n:1}); }
  for(const [k,c] of missed){ if(now1.get(k)?.n) continue; const x=c.x+.025-p[0], y=c.y+.025-p[1], q=[c0*x+s0*y-T[3],c0*y-s0*x-T[7],(c.lo+c.hi)/2-T[11]], [a,b,z]=[0,1,2].map(j=>T[j]*q[0]+T[4+j]*q[1]+T[8+j]*q[2]);      // its middle, seen from the camera
    const u=Math.floor((a/z*K[0]+K[2])/g), v=Math.floor((b/z*K[1]+K[3])/g), e=z>.2&&u>=0&&v>=0&&u<gw&&v<gh&&P[v*gw+u]; if(e&&1/e[5]>z+.1&&--c.n<=0) missed.delete(k); }
  for(const [k,c] of missed) if(Math.hypot(c.x+.025-p[0],c.y+.025-p[1])<HULL||hit.has(k)) missed.delete(k);      // the robot stands there, or the lidar sees it now
  const o=[]; for(const c of missed.values()) if(c.n>=3){ const {x,y}=c, X=x+.05, Y=y+.05, a=c.lo<.07?0:c.lo, b=Math.max(c.hi,a+.02), side=(e,f)=>strip(o,[...e,a],[...f,a],[...f,b],[...e,b],LOOK.cell,.35,LOOK.cell,.5);
    const has=(i,j)=>missed.get(cellOf([x+.025+i*.05,y+.025+j*.05]))?.n>=3; strip(o,[x,y,b],[X,y,b],[X,Y,b],[x,Y,b],LOOK.cell,.6,LOOK.cell,.6); if(!has(0,-1)) side([x,y],[X,y]); if(!has(0,1)) side([x,Y],[X,Y]); if(!has(-1,0)) side([x,y],[x,Y]); if(!has(1,0)) side([X,y],[X,Y]); }
  upload('missed',o); }
function sight(m){
  if(!watch) return; seenT=now(); const im=$('seen').firstChild, v=m.p&&m.T&&gl?surface(m):[]; im.src='data:image/jpeg;base64,'+m.jpg; $('seen').hidden=false; if(!gl) return;
  const pic=new Image(); pic.onload=()=>{ if(!watch) return; if(!film.tex){ filmProgram(); film.tex=gl.createTexture(); film.b=gl.createBuffer(); }
    gl.bindTexture(gl.TEXTURE_2D,film.tex); gl.texImage2D(gl.TEXTURE_2D,0,gl.RGB,gl.RGB,gl.UNSIGNED_BYTE,pic); for(const [a,b] of [[gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE],[gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE],[gl.TEXTURE_MIN_FILTER,gl.LINEAR],[gl.TEXTURE_MAG_FILTER,gl.LINEAR]]) gl.texParameteri(gl.TEXTURE_2D,a,b);
    gl.bindBuffer(gl.ARRAY_BUFFER,film.b); gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(v),gl.DYNAMIC_DRAW); film.n=v.length/6; const t=now(); film.from=film.m&&film.m.p&&m.p?camPose():m.p; film.span=Math.max(.15,Math.min(t-(film.at||0),.5)); film.at=t; film.m=m; }; pic.src=im.src; }
function filmProgram(){
  const q=film.prog=gl.createProgram(), sh=(t,s)=>{ const o=gl.createShader(t); gl.shaderSource(o,s); gl.compileShader(o); gl.attachShader(q,o); };
  // drawn where it is, but tested as if k = 0.15 m nearer: the real wall wins over the block of the map at the same place
  sh(gl.VERTEX_SHADER,'attribute vec3 p;attribute vec3 t;uniform mat4 m;uniform vec3 e;uniform float k;varying vec3 u;varying float d;void main(){gl_Position=m*vec4(p,1.);vec4 q=m*vec4(p+normalize(e-p)*k,1.);gl_Position.z=q.z/q.w*gl_Position.w;u=t;d=gl_Position.w;}');
  sh(gl.FRAGMENT_SHADER,`precision mediump float;varying vec3 u;varying float d;uniform sampler2D s;uniform float g;
void main(){vec2 e=smoothstep(vec2(0.),vec2(.05),min(u.xy,1.-u.xy));gl_FragColor=vec4(mix(mix(texture2D(s,u.xy).rgb,${V(LOOK.cell)},.55*u.z),${V(BG)},smoothstep(2.5*g,9.*g,d)),e.x*e.y);}`);
  gl.bindAttribLocation(q,0,'p'); gl.bindAttribLocation(q,1,'t'); gl.linkProgram(q); film.M=gl.getUniformLocation(q,'m'); for(const u of ['e','g','k']) film[u]=gl.getUniformLocation(q,u); film.q=gl.createBuffer(); }
function filmDraw(M,eye,far,k,b,n){ gl.useProgram(film.prog); gl.bindTexture(gl.TEXTURE_2D,film.tex); gl.uniformMatrix4fv(film.M,false,M); gl.uniform3f(film.e,...eye); gl.uniform1f(film.g,far); gl.uniform1f(film.k,k);
  gl.bindBuffer(gl.ARRAY_BUFFER,b); gl.enableVertexAttribArray(0); gl.enableVertexAttribArray(1); gl.vertexAttribPointer(0,3,gl.FLOAT,false,24,0); gl.vertexAttribPointer(1,3,gl.FLOAT,false,24,12); gl.drawArrays(gl.TRIANGLES,0,n); gl.useProgram(prog); gl.enableVertexAttribArray(U.p); gl.enableVertexAttribArray(U.c); }
const seeing=()=>watch&&film.tex&&now()-seenT<2;
function drawFilm(M,eye){ if(seeing()&&film.n) filmDraw(M,eye,99,.15,film.b,film.n); }      // 99: no distance fade
function camPose(){                          // where the camera view stands: between the last picture's place and the new one's
  if(!stepView) return me; const a=film.from, b=film.m.p, k=Math.min((now()-film.at)/film.span,1); return [a[0]+(b[0]-a[0])*k,a[1]+(b[1]-a[1])*k,a[2]+wrap(b[2]-a[2])*k]; }
function lens(w,h,p){                        // the eye of the camera with the robot at p. The picture fills the screen until 29 % of it would be cut off (1/1.4), the map is drawn around it
  const {T,K,w:W,h:H}=film.m, k=Math.min(Math.max(w/W,h/H),1.4*Math.min(w/W,h/H)), box=[W*k/w,H*k/h], n=.05, z=90; if(!p||!T) return {box};
  const c=Math.cos(p[2]), s=Math.sin(p[2]), at=(a,b)=>[c*a-s*b,s*a+c*b], col=(j,g)=>[...at(g*T[j],g*T[4+j]),g*T[8+j]], r=col(0,1), u=col(1,-1), f=col(2,1), o=at(T[3],T[7]), eye=[p[0]+o[0],p[1]+o[1],T[11]], d=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2], tn=2*K[1]*k/h;
  const look=[r[0],u[0],-f[0],0,r[1],u[1],-f[1],0,r[2],u[2],-f[2],0,-d(r,eye),-d(u,eye),d(f,eye),1], P=[2*K[0]*k/w,0,0,0, 0,tn,0,0, (W-2*K[2])*k/w,(2*K[3]-H)*k/h,(z+n)/(n-z),-1, 0,0,2*z*n/(n-z),0];
  return {box,k,eye,f,r,u,tn,M:mul(P,look)}; }
function drawEyes(w,h){                      // map, picture, then the path and the lidar line. The picture hangs at its place in the room and the eye moves with the robot, so 5 pictures per second still move smoothly
  const m=film.m, v=lens(w,h,m.p&&camPose()), {M,eye,box:[a,b]}=v, one=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]; view=M?v:null; gl.uniform1f(U.g,1);
  const hang=q=>{ gl.bindBuffer(gl.ARRAY_BUFFER,film.q); gl.bufferData(gl.ARRAY_BUFFER,new Float32Array([0,1,2,0,2,3].flatMap(i=>[...q[i],i===1||i===2?1:0,i<2?1:0,0])),gl.DYNAMIC_DRAW); gl.disable(gl.DEPTH_TEST); filmDraw(M||one,eye||[0,0,9],99,0,film.q,6); gl.enable(gl.DEPTH_TEST); };
  if(!M) return hang([[-a,-b,0],[a,-b,0],[a,b,0],[-a,b,0]]);
  const hide=f=>{ gl.colorMask(false,false,false,false); f(); gl.colorMask(true,true,true,true); }, c=Math.cos(m.p[2]), s=Math.sin(m.p[2]), T=m.T, K=m.K;
  put('floor',M,0); gl.depthMask(false); put('grid',M,0); put('ao',M,0); gl.depthMask(true); put('cells',M,0); put('missed',M,0); put('walls',M,0);
  hang([[0,m.h],[m.w,m.h],[m.w,0],[0,0]].map(([u,v])=>{ const x=(u-K[2])/K[0]*4, y=(v-K[3])/K[1]*4, q=[0,4,8].map(j=>T[j]*x+T[j+1]*y+T[j+2]*4+T[j+3]); return [m.p[0]+c*q[0]-s*q[1],m.p[1]+s*q[0]+c*q[1],q[2]]; }));      // 4 m away, seen where there is no depth
  gl.clear(gl.DEPTH_BUFFER_BIT); if(film.n){ filmDraw(M,eye,99,0,film.b,film.n); gl.clear(gl.DEPTH_BUFFER_BIT); hide(()=>filmDraw(M,eye,99,-.15,film.b,film.n)); }      // real things hide the lines behind them. 0.15 m further, so the floor does not
  gl.depthMask(false); put('line',M,0); gl.depthMask(true); hide(()=>{ put('walls',M,0); put('cells',M,0); }); gl.depthMask(false); put('path',M,0); put('goal',M,0); put('drive',M,0); gl.depthMask(true); }
