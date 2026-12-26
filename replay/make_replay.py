# Turns one recorded drive into replay.json, in the format the page gets from bridge.py. Usage: python make_replay.py rec.jsonl t0 t1. Holds the map of the home: keep it on this PC.
import sys,json,base64,math,numpy as np
from scipy.ndimage import distance_transform_edt as edt
f,a,b=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]); out=[]; tf={}; start=None; last=dict(state=0,scan=0,field=0); goal=None; nav='Idle'; r3=lambda p:[round(float(v),3) for v in p]; hits=[]
def comp(a,b): c,s=math.cos(a[2]),math.sin(a[2]); return a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],a[2]+b[2]
for l in open(f):
    d=json.loads(l); start=start or d['r']; t=d['r']-start; k=d['k']; on=a<=t<=b; put=lambda **m:out.append([round(t-a,3),m])
    if t>b: break
    if k=='map':
        m=d; G=np.array(m['data'],np.int8).reshape(m['h'],m['w']); h=m['res']; o=m['o'][:2]; wall=edt(G<65)*h; mapmsg=[0,dict(k='map',w=m['w'],h=m['h'],res=h,o=r3(m['o']),data=base64.b64encode(G.tobytes()).decode())]
    if k=='tf': tf[d['c']]=d['p']
    if k=='goal': goal=d['p']
    if k=='log' and d['name']=='bt_navigator':
        if 'Begin' in d['msg']: nav='Driving'
        if 'succeeded' in d['msg'] or 'failed' in d['msg']: nav='Arrived' if 'succ' in d['msg'] else 'Failed'; goal=None; on and put(k='plan',pts=[])
    if len(tf)<2: continue
    p=comp(tf['odom'],tf['base_footprint'])
    if on and t-last['state']>=.1: last['state']=t; put(k='state',pose=r3(p),goal=goal and r3(goal),nav=nav)
    if on and k=='plan' and nav=='Driving': q=d['pts'][::3]+d['pts'][-1:]; put(k='plan',pts=[round(v,2) for e in q for v in e])
    if on and k=='scan' and t-last['scan']>=.18:
        last['scan']=t; r=np.array(d['ranges'])/1000.; an=d['a0']+d['inc']*np.arange(len(r)); ok=(r>.15)&(r<8); s=max(1,int(ok.sum())//500); q=np.stack([r*np.cos(an),r*np.sin(an)],1)[ok][::s]; put(k='scan',p=r3(p),pts=(q*100).round().astype(int).ravel().tolist())
        c,s=math.cos(p[2]),math.sin(p[2]); hits=np.c_[p[0]+c*q[:,0]-s*q[:,1],p[1]+s*q[:,0]+c*q[:,1]]
    if on and t-last['field']>=1 and len(hits):                    # the recorder has no costmap: Nav2 inflation formula on map + hits, 0.185 m radius, 0.8 m, factor 4
        last['field']=t; u,v=int((p[0]-o[0])/h),int((p[1]-o[1])/h); n=57; x0,y0=max(u-n,0),max(v-n,0); W=(G[y0:v+n,x0:u+n]>=65); c=np.floor((hits-o)/h).astype(int)-[x0,y0]; c=c[(c>=0).all(1)&(c[:,0]<W.shape[1])&(c[:,1]<W.shape[0])]; W=W.copy(); W[c[:,1],c[:,0]]=True
        D=edt(~W)*h; C=np.where(D==0,100,np.where(D<=.185,99,np.where(D<=.8,98*np.exp(-4*(D-.185)),0))).astype(np.int8)[17:-17,17:-17]; put(k='field',w=C.shape[1],h=C.shape[0],res=h,o=r3((o[0]+(x0+17)*h,o[1]+(y0+17)*h,0)),data=base64.b64encode(C.tobytes()).decode())
out=[[0,dict(k='link',up=True)],mapmsg,[0,dict(k='health',cpu=38,bat=79)]]+out; json.dump(out,open('replay.json','w'),separators=(',',':')); print(len(out),'messages',out[-1][0],'s')
