// WebGL setup
// ---- 3D view
const game=$('game'), gl=game.getContext('webgl',{antialias:true}), BG=LOOK.bg, calm=true; let prog,U={},bufs={}; const V=c=>'vec3('+c.map(v=>v.toFixed(3)).join()+')';
if(gl){
  const sh=(t,s)=>{ const o=gl.createShader(t); gl.shaderSource(o,s); gl.compileShader(o); gl.attachShader(prog,o); }; prog=gl.createProgram();
  sh(gl.VERTEX_SHADER,'attribute vec3 p;attribute vec4 c;uniform mat4 m;varying vec4 k;varying float d;void main(){gl_Position=m*vec4(p,1.);k=c;d=gl_Position.w;}');
  // n = 1: what stands between the camera and the robot turns see-through
  sh(gl.FRAGMENT_SHADER,`precision mediump float;varying vec4 k;varying float d;uniform float n;uniform float o;uniform float g;
void main(){float a=k.a*o*mix(1.,clamp((d-.5)/.5,.08,1.),n);gl_FragColor=vec4(mix(k.rgb,${V(BG)},smoothstep(2.5*g,9.*g,d)),a);}`);
  gl.linkProgram(prog); gl.useProgram(prog); for(const u of ['m','n','o','g']) U[u]=gl.getUniformLocation(prog,u); U.p=gl.getAttribLocation(prog,'p'); U.c=gl.getAttribLocation(prog,'c'); gl.enableVertexAttribArray(U.p); gl.enableVertexAttribArray(U.c);
  gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LEQUAL); gl.enable(gl.BLEND); gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA,gl.ONE,gl.ONE_MINUS_SRC_ALPHA);
} else $('hint').textContent='This browser cannot show the 3D map.';
