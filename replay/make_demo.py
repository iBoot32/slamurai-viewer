# Simulates a made-up flat and writes replay.json: planned paths, a lidar with noise, and things that move.
# python make_demo.py      then  python make_scan.py      This replaces replay.json: keep a real recording elsewhere.
import json, base64, math, heapq, random, numpy as np
from scipy.ndimage import distance_transform_edt
random.seed(1); rng=np.random.default_rng(1)
RES=.05; W,H=100,84; DT=.1; SPEED=.25                   # map 5 x 4.2 m
G=np.zeros((H,W),np.int8)
def wall(x0,y0,x1,y1): G[round(y0/RES):round(y1/RES), round(x0/RES):round(x1/RES)]=100
for box in [(0,0,5,.1),(0,4.1,5,4.2),(0,0,.1,4.2),(4.9,0,5,4.2),    # outer walls
            (2.5,0,2.6,.8),(2.5,1.6,2.6,2.45),(2.5,3.25,2.6,4.2),  # middle wall with two doors
            (.1,3.3,.8,4.1),(1.0,1.6,1.65,2.25),(1.6,.1,2.5,.4),   # sofa, table, shelf
            (3.4,3.3,4.4,4.1),(3.45,1.65,4.0,2.15),(4.45,.1,4.9,.75)]: wall(*box)
# things that are not on the map: radius, then places (time, x, y), moving in a straight line between them
MOVERS=[(.12,[(0,.45,1.15),(5,.45,1.15),(11,1.9,1.25),(17,1.9,1.25),(23,.45,1.15)]),   # a person's legs
        (.12,[(0,4.55,2.75),(8,4.55,2.75),(15,3.1,2.45),(22,3.1,2.45),(29,4.55,2.75)]), # a second person
        (.07,[(0,1.9,3.7),(7,1.9,3.7),(12,1.2,2.9),(20,1.2,2.9),(26,1.9,3.7)]),        # a ball
        (.09,[(0,3.15,.45),(99,3.15,.45)])]                                             # a box left on the floor
LOOP=32                                                 # s, the movers start again
KEEP_OFF=.235                                           # m from the robot's centre to a thing, the body is .172
def place(p,t):
    u=t%LOOP
    for (ta,xa,ya),(tb,xb,yb) in zip(p,p[1:]):
        if ta<=u<tb: f=(u-ta)/(tb-ta); return xa+(xb-xa)*f, ya+(yb-ya)*f
    return p[-1][1:]
clock=[0.]*len(MOVERS)                                  # each thing has its own time, it stands still when the robot is in its way
def movers(): return [(*place(p,c),r) for (r,p),c in zip(MOVERS,clock)]
def step_movers(x,y):
    for i,(r,p) in enumerate(MOVERS):
        a=place(p,clock[i]); b=place(p,clock[i]+DT)
        if math.dist(b,(x,y))>=r+KEEP_OFF or math.dist(b,(x,y))>=math.dist(a,(x,y)): clock[i]+=DT
yy,xx=np.mgrid[0:H,0:W]; CX,CY=(xx+.5)*RES,(yy+.5)*RES
def plan(a,b,things):                                   # A* on the grid, dearer near walls
    d=distance_transform_edt(G==0)*RES
    for x,y,r in things: d=np.minimum(d,np.hypot(CX-x,CY-y)-r)
    cost=1+np.clip((.3-d)/.1,0,1); free=d>.2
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
x,y,yaw=.5,.6,0.; t=0.; n=0; closest=gap=9      # like the real robot: the body keeps its heading, the omni wheels drive any way
for goal in [(2.05,1.0),(4.2,1.2),(4.4,2.45),(3.0,2.9),(1.6,2.9),(.55,2.6),(.5,.6)]:
    path=None; start=t
    while math.dist((x,y),goal)>.08:
        assert t-start<90, ('stuck on the way to',goal)
        step_movers(x,y); things=movers()
        if n%5==0 or not path:                          # plan again twice a second, around what moves
            path=plan((x,y),goal,things) or path
            assert path, ('no way from',(round(x,2),round(y,2)),'to',goal,round(t))
            out.append([round(t,3),dict(k='plan',pts=[round(v,2) for q in path for v in q])])
        near=min(range(len(path)),key=lambda i:math.dist(path[i],(x,y)))
        aim=next((q for q in path[near:] if math.dist(q,(x,y))>.2),goal)
        head=math.atan2(aim[1]-y,aim[0]-x); v=SPEED*DT
        nx,ny=x+v*math.cos(head), y+v*math.sin(head)
        if all(math.dist((nx,ny),(a,b))>r+KEEP_OFF or math.dist((nx,ny),(a,b))>math.dist((x,y),(a,b)) for a,b,r in things): x,y=nx,ny      # else wait
        gap=min(gap,*[math.dist((x,y),(a,b))-r for a,b,r in things])
        closest=min(closest,distance_transform_edt(G==0)[int(y/RES),int(x/RES)]*RES)
        out.append([round(t,3),dict(k='state',pose=r3((x,y,yaw)),goal=r3((*goal,yaw)),nav='Driving')])
        if n%2==0: out.append([round(t,3),dict(k='scan',p=r3((x,y,yaw)),pts=lidar(x,y,yaw,things))])
        t+=DT; n+=1
    out.append([round(t,3),dict(k='plan',pts=[])])
    for _ in range(6):
        step_movers(x,y)
        out.append([round(t,3),dict(k='state',pose=r3((x,y,yaw)),goal=None,nav='Arrived')])
        if n%2==0: out.append([round(t,3),dict(k='scan',p=r3((x,y,yaw)),pts=lidar(x,y,yaw,movers()))])
        t+=DT; n+=1
json.dump(out,open('replay.json','w'),separators=(',',':'))
assert closest>.19 and closest<.3 and gap>.2 and sum(q['k']=='scan' for _,q in out)>100
print(len(out),'messages',round(t),'s, closest wall',round(float(closest),2),'m, closest thing',round(gap,2),'m')
