// Predict, then correct. Works for any robot: it needs poses [x, y, heading] and, when driving by hand, the command.
// Each frame: move the drawn pose by the velocity (predict), then pull it a part of the way to "last real pose + velocity * its age" (correct).
const PR={ACC:.4, WACC:2, TAU:.35, AHEAD:.45, SNAP:.5};      // m/s^2, rad/s^2 the robot speeds up; s to blend an error away; s it may run past the last pose; m that is a jump
function predictor(){ return {h:[], v:[0,0,0], p:null, off:Infinity}; }
// a real pose. at = when it arrived, sent = the sender's clock (optional): with it, network delay that varies does not move the pose in time
function predictFix(s,pose,at,sent){
  let t=at; if(sent!==undefined){ if(at-sent-s.off>2) s.off=at-sent;      // the sender's clock restarted
    s.off=Math.min(s.off+.0005,at-sent); t=sent+s.off; }      // off = smallest delay seen, rising slowly if the clocks drift
  s.h.push([t,...pose]); while(s.h.length>2&&s.h[0][0]<t-.35) s.h.shift(); }
// one frame. cmd = velocity asked for in the robot's frame [forward, left, turn], or null when something else drives
function predictStep(s,dt,t,cmd){
  const n=s.h.length; if(!n) return null;
  const b=s.h[n-1], a=s.h[0], turn=(x,y)=>Math.atan2(Math.sin(x-y),Math.cos(x-y));
  if(!s.p||Math.hypot(b[1]-s.p[0],b[2]-s.p[1])>PR.SNAP){ s.p=[b[1],b[2],b[3]]; s.v=[0,0,0]; if(n>1&&Math.hypot(b[1]-a[1],b[2]-a[2])>PR.SNAP) s.h=[b]; return s.p; }
  let to=cmd; if(!to){ const T=b[0]-a[0], dx=b[1]-a[1], dy=b[2]-a[2], c=Math.cos(a[3]), q=Math.sin(a[3]); to=T>.05&&t-b[0]<.5?[(c*dx+q*dy)/T,(c*dy-q*dx)/T,turn(b[3],a[3])/T]:[0,0,0]; }      // measured
  for(let i=0;i<3;i++){ const most=(i<2?PR.ACC:PR.WACC)*dt; s.v[i]+=Math.max(-most,Math.min(most,to[i]-s.v[i])); }
  const move=(p,T)=>{ const h=p[2]+s.v[2]*T/2, c=Math.cos(h), q=Math.sin(h); return [p[0]+(c*s.v[0]-q*s.v[1])*T, p[1]+(q*s.v[0]+c*s.v[1])*T, p[2]+s.v[2]*T]; };
  s.p=move(s.p,dt);                                                                   // predict
  const want=move([b[1],b[2],b[3]],Math.max(0,Math.min(PR.AHEAD,t-b[0]))), k=1-Math.exp(-dt/PR.TAU);      // correct
  s.p[0]+=(want[0]-s.p[0])*k; s.p[1]+=(want[1]-s.p[1])*k; s.p[2]+=turn(want[2],s.p[2])*k; return s.p; }
if(typeof module!=='undefined') module.exports={PR,predictor,predictFix,predictStep};
