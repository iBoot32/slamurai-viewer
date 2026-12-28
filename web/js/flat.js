// trial view, only with ?flat in the address: the camera picture on a level floor and on straight walls fitted to the depth
const projected=(memory,hybrid)=>{
  const cv=document.createElement('canvas'), cx2=cv.getContext('2d'); let prog2=null, cur=null;
  const make=()=>{ prog2=gl.createProgram(); const sh=(t,s)=>{ const o=gl.createShader(t); gl.shaderSource(o,s); gl.compileShader(o); if(!gl.getShaderParameter(o,gl.COMPILE_STATUS)) throw gl.getShaderInfoLog(o); gl.attachShader(prog2,o); };
    sh(gl.VERTEX_SHADER,'attribute vec3 p;attribute float a;varying float va;uniform mat4 m,W;uniform vec3 eye;uniform float k;varying vec3 c;varying float h;void main(){va=a;gl_Position=m*vec4(p,1.);vec4 q=m*vec4(p+normalize(eye-p)*k,1.);gl_Position.z=q.z/q.w*gl_Position.w;c=(W*vec4(p,1.)).xyz;h=p.z;}');
    sh(gl.FRAGMENT_SHADER,`precision highp float;varying vec3 c;varying float h;uniform sampler2D s,dz;uniform vec4 K;uniform vec2 S;uniform float al,top;varying float va;
void main(){ if(c.z<.15) discard; vec2 u=(K.xy*c.xy/c.z+K.zw)/S; if(u.x<0.||u.y<0.||u.x>1.||u.y>1.) discard;
  float d=texture2D(dz,u).r*8.; float tol=.07+.05*c.z;
  if(d>0. && d<c.z-tol) discard;                       // something stands in front: no spill past an object
  if(d>0. && d>c.z+2.*tol && h>.02) discard;           // the camera looks past this wall: it is not there
  if(h>top) discard;                                    // wall tops are above the camera
  vec2 e=smoothstep(vec2(0.),vec2(.14,.14),min(u,1.-u)); float far=1.-smoothstep(2.5,4.8,c.z);
  vec3 col=texture2D(s,u).rgb; float l=dot(col,vec3(.3,.6,.1)); col=mix(col,vec3(l),.25)*.85+vec3(.2,.23,.29)*.15;
  gl_FragColor=vec4(col,al*e.x*e.y*far*va); }`);
    gl.bindAttribLocation(prog2,0,'p'); gl.bindAttribLocation(prog2,1,'a'); gl.linkProgram(prog2); };
  const tex=(data,w,h,fmt)=>{ const t=gl.createTexture(); gl.bindTexture(gl.TEXTURE_2D,t); gl.pixelStorei(gl.UNPACK_ALIGNMENT,1); if(w) gl.texImage2D(gl.TEXTURE_2D,0,fmt,w,h,0,fmt,gl.UNSIGNED_BYTE,data); else gl.texImage2D(gl.TEXTURE_2D,0,gl.RGB,gl.RGB,gl.UNSIGNED_BYTE,data);
    for(const [a,b] of [[gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE],[gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE],[gl.TEXTURE_MIN_FILTER,w?gl.NEAREST:gl.LINEAR],[gl.TEXTURE_MAG_FILTER,w?gl.NEAREST:gl.LINEAR]]) gl.texParameteri(gl.TEXTURE_2D,a,b); return t; };
  let lev=null; const level=m=>{ const raw=bytes(m.z), G=new Uint16Array(raw.buffer), [fx,fy,cx,cy]=m.K, T=m.T.slice(), F=[];
    for(let j=0;j<m.gh;j+=2) for(let i=0;i<m.gw;i+=2){ const z=G[j*m.gw+i]/1000; if(z<.2) continue; const a=((i+.5)*m.g-cx)/fx*z, b=((j+.5)*m.g-cy)/fy*z, q=[0,4,8].map(k=>T[k]*a+T[k+1]*b+T[k+2]*z+T[k+3]); if(Math.abs(q[2])<.06&&q[0]<2.5) F.push(q); }
    let c=[0,0,0]; for(let it=0;it<4&&F.length>60;it++){ const use=F.filter(q=>Math.abs(q[2]-c[0]*q[0]-c[1]*q[1]-c[2])<(it?.02:.06)); if(use.length<60) break;      // least squares z = a x + b y + c
      const M=[[0,0,0,0],[0,0,0,0],[0,0,0,0]]; for(const q of use){ const v=[q[0],q[1],1]; for(let i=0;i<3;i++){ for(let j=0;j<3;j++) M[i][j]+=v[i]*v[j]; M[i][3]+=v[i]*q[2]; } }
      for(let i=0;i<3;i++) for(let k=0;k<3;k++) if(k!==i){ const f=M[k][i]/M[i][i]; for(let j=i;j<4;j++) M[k][j]-=f*M[i][j]; } c=M.map((r,i)=>r[3]/r[i]); }
    lev=lev?lev.map((v,i)=>v+.2*(c[i]-v)):c; c=lev;
    for(let j=0;j<3;j++) T[8+j]-=c[0]*T[j]+c[1]*T[4+j]; T[11]-=c[0]*T[3]+c[1]*T[7]+c[2]; return {...m,T}; };
  const tracks=[];      // walls seen so far, on the map: direction u, offset r along the normal, from a to b, height h
  const solids=(m,P)=>{ const o=[], pts=P.filter(q=>q&&q[2]>.05&&q[2]<.9); let left=pts.slice(), seed=1; const rnd=n=>(seed=seed*16807%2147483647)%n, seen=new Set();
    for(let l=0;l<6&&left.length>150;l++){ let best=null, bn=0; for(let t=0;t<120;t++){ const a=left[rnd(left.length)], b=left[rnd(left.length)], dx=b[0]-a[0], dy=b[1]-a[1], L=Math.hypot(dx,dy); if(L<.25) continue; let n=0; for(let i=0;i<left.length;i+=3) if(Math.abs((left[i][0]-a[0])*dy-(left[i][1]-a[1])*dx)/L<.03+.008*left[i][3]**2) n++; if(n>bn){ bn=n; best=[a[0],a[1],dx/L,dy/L]; } }
      if(!best||bn<50) break; let [x,y,ux,uy]=best; const near_=q=>Math.abs((q[0]-x)*uy-(q[1]-y)*ux)<.04+.01*q[3]**2;
      { const In=left.filter(near_); let mx=0,my=0,xx=0,xy=0,yy=0; for(const q of In){ mx+=q[0]; my+=q[1]; } mx/=In.length; my/=In.length; for(const q of In){ const a=q[0]-mx, b=q[1]-my; xx+=a*a; xy+=a*b; yy+=b*b; } const w=.5*Math.atan2(2*xy,xx-yy); x=mx; y=my; ux=Math.cos(w); uy=Math.sin(w); }      // refit through all of them
      const In=left.filter(near_); left=left.filter(q=>!near_(q)); if(In.length<220) continue;
      let e2=0, far=0; for(const q of In){ e2+=((q[0]-x)*uy-(q[1]-y)*ux)**2; far+=q[3]; } if(Math.sqrt(e2/In.length)>.015+.006*(far/In.length)**2) continue;      // badly fitted: not a flat wall
      const B=new Map(); for(const q of In){ const k=Math.floor(((q[0]-x)*ux+(q[1]-y)*uy)/.05), e=B.get(k)||[0,0]; e[0]++; e[1]=Math.max(e[1],q[2]); B.set(k,e); }
      const K=[...B.keys()].filter(k=>B.get(k)[0]>=2).sort((a,b)=>a-b); let i=0; while(i<K.length){ let j=i; while(j+1<K.length&&K[j+1]-K[j]<=8) j++;
        if(K[j]-K[i]>=7){ const a=K[i]*.05, b=(K[j]+1)*.05, hs=K.slice(i,j+1).map(k=>B.get(k)[1]).sort((p,q)=>p-q), h=Math.min(.9,hs[Math.floor(hs.length*.9)]), A=[x+ux*a,y+uy*a], E=[x+ux*b,y+uy*b];
          let t=tracks.find(t=>{ if(seen.has(t)||Math.abs(t.ux*uy-t.uy*ux)>.2) return false; const mx=(A[0]+E[0])/2, my=(A[1]+E[1])/2; if(Math.abs(my*t.ux-mx*t.uy-t.r)>.14) return false; const s=[A,E].map(p=>p[0]*t.ux+p[1]*t.uy); return Math.max(...s)>t.a-.3&&Math.min(...s)<t.b+.3; });
          if(!t){ const s=[A,E].map(p=>p[0]*ux+p[1]*uy); tracks.push(t={ux,uy,r:A[1]*ux-A[0]*uy,a:s[0],b:s[1],h,age:1,miss:0}); }
          else { const s=[A,E].map(p=>p[0]*t.ux+p[1]*t.uy), lo=Math.min(...s), hi=Math.max(...s), k=.25, sign=t.ux*ux+t.uy*uy<0?-1:1, vx=t.ux+k*(sign*ux-t.ux), vy=t.uy+k*(sign*uy-t.uy), n=Math.hypot(vx,vy), mx=(A[0]+E[0])/2, my=(A[1]+E[1])/2;
            t.ux=vx/n; t.uy=vy/n; t.r+=k*(my*t.ux-mx*t.uy-t.r); t.a+=(lo<t.a?.6:.08)*(lo-t.a); t.b+=(hi>t.b?.6:.08)*(hi-t.b); t.h+=(h>t.h?.5:.1)*(h-t.h); t.age++; t.miss=0; }      // grows fast, shrinks slowly
          seen.add(t); }
        i=j+1; } }
    const cam=[m.p[0],m.p[1]], f=[Math.cos(m.p[2]),Math.sin(m.p[2])];
    for(let i=tracks.length-1;i>=0;i--){ const t=tracks[i]; if(!seen.has(t)){ const s=(t.a+t.b)/2, dx=t.ux*s-t.uy*t.r-cam[0], dy=t.uy*s+t.ux*t.r-cam[1], d=Math.hypot(dx,dy); if(d<3&&(dx*f[0]+dy*f[1])/d>.8) t.miss++; }      // forgotten only while the camera faces it
      if(t.miss>8||(t.age<3&&!seen.has(t))){ tracks.splice(i,1); continue; } if(t.age<3) continue;
      const al=Math.min(1,(t.age-2)/4), L=t.b-t.a, e=Math.min(.14,L/3), S=[t.a,t.a+e,t.b-e,t.b], As=[0,al,al,0], Z=[0,Math.max(.02,t.h-.12),t.h], Az=[1,1,0];
      for(let i2=0;i2<3;i2++) for(let j=0;j<2;j++){ const q=(s,z,a)=>[[t.ux*s-t.uy*t.r,t.uy*s+t.ux*t.r,z],a], Q=[q(S[i2],Z[j],As[i2]*Az[j]),q(S[i2+1],Z[j],As[i2+1]*Az[j]),q(S[i2+1],Z[j+1],As[i2+1]*Az[j+1]),q(S[i2],Z[j+1],As[i2]*Az[j+1])]; for(const k of [0,1,2,0,2,3]) vert(o,Q[k][0],[0,0,0],Q[k][1]); } }
    const onPlane=q=>tracks.some(t=>{ const s=q[0]*t.ux+q[1]*t.uy; return s>t.a-.08&&s<t.b+.08&&Math.abs(q[1]*t.ux-q[0]*t.uy-t.r)<.08+.01*q[3]**2; });
    const R=P.map(q=>q&&q[2]>.035&&q[2]<.6&&q[3]<2.5&&!onPlane(q)?q:null), same=(a,b)=>a&&b&&Math.abs(a[3]-b[3])<.03+.03*a[3], tri=(a,b,d)=>{ if(same(a,b)&&same(b,d)&&same(a,d)) for(const q of [a,b,d]) vert(o,q,[0,0,0],1); };
    for(let j=0;j+1<m.gh;j++) for(let i=0;i+1<m.gw;i++){ const k=j*m.gw+i; tri(R[k],R[k+1],R[k+m.gw]); tri(R[k+1],R[k+m.gw+1],R[k+m.gw]); }
    return o; };
  const build=(m,pic)=>{ if(hybrid) m=level(m); const t0=performance.now(), raw=bytes(m.z), G=new Uint16Array(raw.buffer), {gw,gh,g,T}=m, [fx,fy,cx,cy]=m.K, c=Math.cos(m.p[2]), s=Math.sin(m.p[2]);
    const med=new Float32Array(gw*gh), D=new Uint8Array(gw*gh);      // 3x3 middle value: single bad points go, edges stay
    for(let j=0;j<gh;j++) for(let i=0;i<gw;i++){ const a=[]; for(let y=-1;y<2;y++) for(let x=-1;x<2;x++){ const X=i+x,Y=j+y; if(X>=0&&Y>=0&&X<gw&&Y<gh&&G[Y*gw+X]>200) a.push(G[Y*gw+X]); } a.sort((p,q)=>p-q); const z=a.length>=5?a[a.length>>1]/1000:0; med[j*gw+i]=z; D[j*gw+i]=z?Math.max(1,Math.min(255,Math.round(z/8*255))):0; }
    const P=[]; for(let j=0;j<gh;j++) for(let i=0;i<gw;i++){ const z=med[j*gw+i]; if(!z||z>4){ P.push(null); continue; }
      const a=((i+.5)*g-cx)/fx*z, b=((j+.5)*g-cy)/fy*z, q=[0,4,8].map(k=>T[k]*a+T[k+1]*b+T[k+2]*z+T[k+3]), x=m.p[0]+c*q[0]-s*q[1], y=m.p[1]+s*q[0]+c*q[1];
      const u=Math.floor((x-near.ox)/near.R), v=Math.floor((y-near.oy)/near.R); let wall=false; for(let k=-2;k<3;k++) for(let l=-2;l<3;l++) if(near.occ[(v+l)*near.w+u+k]) wall=true;
      if(hybrid){ P.push([x,y,q[2],z]); continue; }
      P.push(q[2]>.04&&q[2]<.6&&z<3&&!wall&&u>=0&&v>=0&&u<near.w&&v<near.h&&near.free[v*near.w+u]?[x,y,q[2],z]:null); }
    let o=[]; if(hybrid) o=solids(m,P); else { const same=(a,b)=>a&&b&&Math.abs(a[3]-b[3])<.04+.04*a[3], tri=(a,b,d)=>{ if(same(a,b)&&same(b,d)&&same(a,d)) for(const q of [a,b,d]) vert(o,q,[0,0,0],1); };
    for(let j=0;j+1<gh;j++) for(let i=0;i+1<gw;i++){ const k=j*gw+i; tri(P[k],P[k+1],P[k+gw]); tri(P[k+1],P[k+gw+1],P[k+gw]); } }
    // world -> camera: take away the robot's place and turn, then the camera's place and tilt (transposed)
    const tx=m.p[0]+c*T[3]-s*T[7], ty=m.p[1]+s*T[3]+c*T[7], tz=T[11], col=j=>[c*T[j]-s*T[4+j], s*T[j]+c*T[4+j], T[8+j]], A=[col(0),col(1),col(2)];
    const W=[A[0][0],A[1][0],A[2][0],0, A[0][1],A[1][1],A[2][1],0, A[0][2],A[1][2],A[2][2],0, ...A.map(a=>-(a[0]*tx+a[1]*ty+a[2]*tz)),1];
    const b=gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER,b); gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(o),gl.STATIC_DRAW);
    const key={W,K:[fx,fy,cx,cy],S:[m.w,m.h],p:m.p,s:tex(pic),dz:tex(D,gw,gh,gl.LUMINANCE),b,n:o.length/7}; return key; };
  const draw=(M,k,al,eye)=>{ gl.useProgram(prog2); const L=n=>gl.getUniformLocation(prog2,n); gl.uniformMatrix4fv(L('m'),false,M); gl.uniformMatrix4fv(L('W'),false,k.W); gl.uniform4f(L('K'),...k.K); gl.uniform2f(L('S'),...k.S); gl.uniform1f(L('al'),al);
    gl.activeTexture(gl.TEXTURE1); gl.bindTexture(gl.TEXTURE_2D,k.dz); gl.uniform1i(L('dz'),1); gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D,k.s); gl.uniform1i(L('s'),0);
    gl.uniform3f(L('eye'),...eye); gl.uniform1f(L('top'),hybrid?.92:.345); let part=0; for(const [buf,n] of [freeFloor(),hybrid?[0,0]:[bufs.walls?.b,bufs.walls?.n],[k.b,k.n]]){ gl.uniform1f(L('k'),hybrid&&part===2?.35:0); part++; if(!n) continue; gl.bindBuffer(gl.ARRAY_BUFFER,buf); gl.enableVertexAttribArray(0); gl.enableVertexAttribArray(1); gl.vertexAttribPointer(0,3,gl.FLOAT,false,28,0); gl.vertexAttribPointer(1,1,gl.FLOAT,false,28,24); gl.drawArrays(gl.TRIANGLES,0,n); } };
  let ff=null; const freeFloor=()=>{ if(ff&&ff[2]===near) return ff; const o=[], R=near.R; let F=near.free; if(hybrid){ const W2=near.w, G=new Uint8Array(F.length); for(let y=0;y<near.h;y++) for(let x=0;x<W2;x++) if(F[y*W2+x]) for(let j=-12;j<13;j++) for(let i=-12;i<13;i++){ const X=x+i,Y=y+j; if(X>=0&&Y>=0&&X<W2&&Y<near.h) G[Y*W2+X]=1; } F=G; } for(let y=0;y<near.h;y++) for(let x=0;x<near.w;x++) if(F[y*near.w+x]){ let e=x; while(e<near.w&&F[y*near.w+e]) e++; const a=near.ox+x*R, b=near.ox+e*R, c=near.oy+y*R; quad(o,[a,c,.003],[b,c,.003],[b,c+R,.003],[a,c+R,.003],[0,0,0],1); x=e; }
    const buf=gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER,buf); gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(o),gl.STATIC_DRAW); return (ff&&gl.deleteBuffer(ff[0]),ff=[buf,o.length/7,near]); };
  let bf=null; const bigFloor=()=>{ if(bf) return bf; const o=[], a=-40, b=40; quad(o,[a,a,.003],[b,a,.003],[b,b,.003],[a,b,.003],[0,0,0],1); const buf=gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER,buf); gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(o),gl.STATIC_DRAW); return bf=[buf,6]; };
  drawFilm=(M,eye)=>{ if(!cur||!seeing()) return; if(!prog2) return; gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(-2,-2); gl.depthFunc(gl.LEQUAL); gl.depthMask(false);
    draw(M,cur,.95,eye); gl.disable(gl.POLYGON_OFFSET_FILL); gl.depthMask(true); gl.useProgram(prog); gl.enableVertexAttribArray(U.p); gl.enableVertexAttribArray(U.c); };
  const base=sight;
  sight=m=>{ base(m); if(!watch||!m.p||!m.T||!near||!m.z) return;
    const pic=new Image(); pic.onload=()=>{ if(!prog2) make(); const old=cur; cur=build(m,pic); if(old){ gl.deleteTexture(old.s); gl.deleteTexture(old.dz); gl.deleteBuffer(old.b); } gl.useProgram(prog); }; pic.src='data:image/jpeg;base64,'+m.jpg; };
};
projected(false,true);
