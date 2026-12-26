# Simulates a made-up flat and writes replay.json: planned paths, a lidar with noise, and things that move.
# python make_demo.py      then  python make_scan.py      This replaces replay.json: keep a real recording elsewhere.
import json, base64, math, heapq, random, numpy as np
from scipy.ndimage import distance_transform_edt
random.seed(1); rng=np.random.default_rng(1)
RES=.05; W,H=140,120; DT=.1; SPEED=.28                  # map 7 x 6 m
G=np.zeros((H,W),np.int8)
def wall(x0,y0,x1,y1): G[round(y0/RES):round(y1/RES), round(x0/RES):round(x1/RES)]=100
for box in [(0,0,7,.1),(0,5.9,7,6),(0,0,.1,6),(6.9,0,7,6),          # outer walls
            (3.4,0,3.5,2.1),(3.4,3.1,3.5,4.0),(3.4,5.0,3.5,6),      # middle wall with two doors
            (.1,4.6,1.0,5.9),(1.4,2.3,2.3,3.1),(2.6,.1,3.4,.6),     # sofa, table, shelf
            (4.6,4.7,6.2,5.9),(5.0,2.2,5.6,2.9),(6.3,.1,6.9,1.3)]: wall(*box)
# things that are not on the map: radius, then places (time, x, y), moving in a straight line between them
MOVERS=[(.16,[(0,1.0,1.4),(6,1.0,1.4),(12,2.9,1.9),(20,2.9,1.9),(27,1.0,1.4)]),      # a person's legs
        (.16,[(0,6.3,3.9),(14,6.3,3.9),(22,4.2,3.2),(34,4.2,3.2),(42,6.3,3.9)]),      # a second person
        (.08,[(0,2.2,4.2),(9,2.2,4.2),(15,1.0,3.6),(30,1.0,3.6),(36,2.2,4.2)]),       # a ball
        (.12,[(0,4.3,1.0),(99,4.3,1.0)])]                                              # a box left on the floor
LOOP=48                                                 # s, the movers start again
def movers(t):
    out=[]
    for r,p in MOVERS:
        u=t%LOOP; x,y=p[-1][1:]
        for (ta,xa,ya),(tb,xb,yb) in zip(p,p[1:]):
            if ta<=u<tb: f=(u-ta)/(tb-ta); x,y=xa+(xb-xa)*f, ya+(yb-ya)*f; break
        out.append((x,y,r))
    return out
yy,xx=np.mgrid[0:H,0:W]; CX,CY=(xx+.5)*RES,(yy+.5)*RES
def plan(a,b,things):                                   # A* on the grid, dearer near walls
    d=distance_transform_edt(G==0)*RES
    for x,y,r in things: d=np.minimum(d,np.hypot(CX-x,CY-y)-r)
    cost=1+4*np.clip((.45-d)/.27,0,1); free=d>.18
    s=(int(a[0]/RES),int(a[1]/RES)); g=(int(b[0]/RES),int(b[1]/RES)); best={s:0}; came={}; q=[(0,s)]
    while q:
        _,c=heapq.heappop(q)
        if c==g: break
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            n=(c[0]+dx,c[1]+dy)
            if not (0<=n[0]<W and 0<=n[1]<H) or not free[n[1],n[0]]: continue
            v=best[c]+math.hypot(dx,dy)*cost[n[1],n[0]]
            if v<best.get(n,1e18): best[n]=v; came[n]=c; heapq.heappush(q,(v+math.dist(n,g),n))
    if g not in came: return None
    path=[g]
    while path[-1]!=s: path.append(came[path[-1]])
    p=[((i+.5)*RES,(j+.5)*RES) for i,j in path[::-1]]
    for _ in range(6): p=[p[0]]+[((u[0]+2*v[0]+w[0])/4,(u[1]+2*v[1]+w[1])/4) for u,v,w in zip(p,p[1:],p[2:])]+[p[-1]]
    return p
def lidar(x,y,yaw,things):                              # 500 rays, 1.5 cm steps, first wall or thing, 8 mm noise
    an=np.linspace(0,2*math.pi,500,endpoint=False); r=np.arange(.15,8,.015)
    X=x+np.outer(np.cos(yaw+an),r); Y=y+np.outer(np.sin(yaw+an),r)
    hit=G[np.clip((Y/RES).astype(int),0,H-1), np.clip((X/RES).astype(int),0,W-1)]>0
    for tx,ty,tr in things: hit|=(X-tx)**2+(Y-ty)**2<tr*tr
    ok=hit.any(1); d=r[hit.argmax(1)][ok]+rng.normal(0,.008,ok.sum()); an=an[ok]
    return np.round(np.c_[d*np.cos(an),d*np.sin(an)]*100).astype(int).ravel().tolist()
r3=lambda p:[round(float(v),3) for v in p]
out=[[0,dict(k='link',up=True)],[0,dict(k='map',w=W,h=H,res=RES,o=[0,0,0],data=base64.b64encode(G.tobytes()).decode())],[0,dict(k='health',cpu=38,bat=79)]]
x,y,yaw=.7,.7,0.; t=0.; n=0; closest=9
for goal in [(2.9,1.2),(5.9,1.9),(6.2,3.4),(4.2,4.4),(2.6,4.6),(.7,3.6),(.7,.7)]:
    path=None; start=t
    while math.dist((x,y),goal)>.08:
        assert t-start<60, ('stuck on the way to',goal)
        things=movers(t)
        if n%5==0 or not path:                          # plan again twice a second, around what moves
            path=plan((x,y),goal,things) or path
            assert path, ('no way from',(round(x,2),round(y,2)),'to',goal,round(t))
            out.append([round(t,3),dict(k='plan',pts=[round(v,2) for q in path for v in q])])
        near=min(range(len(path)),key=lambda i:math.dist(path[i],(x,y)))
        aim=next((q for q in path[near:] if math.dist(q,(x,y))>.2),goal)
        head=math.atan2(aim[1]-y,aim[0]-x); turn=math.atan2(math.sin(head-yaw),math.cos(head-yaw)); yaw+=max(-.15,min(.15,turn))
        v=SPEED*DT*max(.3,1-abs(turn))                  # the omni wheels drive at the aim point while the body still turns
        nx,ny=x+v*math.cos(head), y+v*math.sin(head)
        if all(math.dist((nx,ny),(a,b))>r+.17 or math.dist((nx,ny),(a,b))>math.dist((x,y),(a,b)) for a,b,r in things): x,y=nx,ny      # else wait
        closest=min(closest,distance_transform_edt(G==0)[int(y/RES),int(x/RES)]*RES)
        out.append([round(t,3),dict(k='state',pose=r3((x,y,yaw)),goal=r3((*goal,head)),nav='Driving')])
        if n%2==0: out.append([round(t,3),dict(k='scan',p=r3((x,y,yaw)),pts=lidar(x,y,yaw,things))])
        t+=DT; n+=1
    out.append([round(t,3),dict(k='plan',pts=[])])
    for _ in range(6):
        out.append([round(t,3),dict(k='state',pose=r3((x,y,yaw)),goal=None,nav='Arrived')])
        if n%2==0: out.append([round(t,3),dict(k='scan',p=r3((x,y,yaw)),pts=lidar(x,y,yaw,movers(t)))])
        t+=DT; n+=1
json.dump(out,open('replay.json','w'),separators=(',',':'))
assert closest>.15 and sum(q['k']=='scan' for _,q in out)>100
print(len(out),'messages',round(t),'s, closest wall',round(float(closest),2),'m')
