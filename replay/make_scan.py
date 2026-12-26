# Makes scan.json from replay.json: the same drive, but the map only shows what the lidar has seen so far. Stands in for a scan at /?replay
import json,base64,numpy as np
R=json.load(open('replay.json')); m=next(q for _,q in R if q['k']=='map'); w,h,r=m['w'],m['h'],m['res']; o=np.array(m['o'][:2]); M=np.frombuffer(base64.b64decode(m['data']),np.int8).reshape(h,w); S=np.full_like(M,-1); out=[]; last=-9
for t,q in R:
    if q['k'] in ('map','field','plan'): continue
    if q['k']=='state': q=dict(q,goal=None,nav='Manual')
    out.append([t,q])
    if q['k']!='scan': continue
    x,y,a=q['p']; p=np.array(q['pts'],float).reshape(-1,2)/100; c,s=np.cos(a),np.sin(a); e=np.c_[x+c*p[:,0]-s*p[:,1],y+s*p[:,0]+c*p[:,1]]; f=np.arange(0,1.0,.004)[:,None,None]
    ij=np.floor(((np.array([x,y])+(e-[x,y])*f)-o)/r).astype(int).reshape(-1,2); hit=np.floor((e-o)/r).astype(int); hit=np.concatenate([hit+[i,j] for i in (-1,0,1) for j in (-1,0,1)]); ij=np.r_[ij,hit]; ij=ij[(ij>=0).all(1)&(ij[:,0]<w)&(ij[:,1]<h)]; S[ij[:,1],ij[:,0]]=M[ij[:,1],ij[:,0]]
    if t-last>=2:
        last=t; k=np.argwhere(S>=0); (b,a0),(d,c0)=k.min(0),k.max(0)+1; G=S[b:d,a0:c0]; out.append([t,dict(k='map',w=int(c0-a0),h=int(d-b),res=r,o=[round(float(o[0]+a0*r),3),round(float(o[1]+b*r),3),0],data=base64.b64encode(G.tobytes()).decode())])
json.dump(out,open('scan.json','w'),separators=(',',':')); print(len(out),'messages')
