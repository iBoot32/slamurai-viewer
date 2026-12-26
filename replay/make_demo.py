# Writes replay.json for a made-up room, so /?replay, pictures and clips work without a real recording.
# python make_demo.py      then  python make_scan.py
import json, base64, math, numpy as np
RES=.05; W,H=120,100                                    # 6 x 5 m
G=np.zeros((H,W),np.int8)
def wall(x0,y0,x1,y1): G[round(y0/RES):round(y1/RES), round(x0/RES):round(x1/RES)]=100
for box in [(0,0,6,.1),(0,4.9,6,5),(0,0,.1,5),(5.9,0,6,5),(2.4,1.8,3.8,3.0),(.1,3.6,1.3,4.9),(4.6,.1,5.9,.7),(4.9,3.2,5.3,3.6)]: wall(*box)
ROUTE=[(.8,.8),(3.9,.9),(4.7,1.8),(4.4,4.2),(2.0,4.0),(1.5,2.4),(.8,.8)]; SPEED=.25
r3=lambda p:[round(float(v),3) for v in p]
out=[[0,dict(k='link',up=True)],[0,dict(k='map',w=W,h=H,res=RES,o=[0,0,0],data=base64.b64encode(G.tobytes()).decode())],[0,dict(k='health',cpu=38,bat=79)]]
t=0; yaw=0
for n,(a,b) in enumerate(zip(ROUTE,ROUTE[1:])):
    d=math.dist(a,b); steps=int(d/SPEED/.1); head=math.atan2(b[1]-a[1],b[0]-a[0])
    for i in range(steps):
        f=i/steps; x=a[0]+(b[0]-a[0])*f; y=a[1]+(b[1]-a[1])*f
        turn=math.atan2(math.sin(head-yaw),math.cos(head-yaw)); yaw+=max(-.1,min(.1,turn))
        out.append([round(t,3),dict(k='state',pose=r3((x,y,yaw)),goal=r3((b[0],b[1],head)),nav='Driving')])
        if i%5==0:                                      # path: the rest of this leg
            out.append([round(t,3),dict(k='plan',pts=[round(v,2) for j in range(21) for v in (x+(b[0]-x)*j/20, y+(b[1]-y)*j/20)])])
        if i%2==0:                                      # lidar: march each ray to the first wall cell
            pts=[]
            for an in np.arange(0,2*math.pi,math.radians(1.5)):
                for r in np.arange(.15,8,.02):
                    cx=int((x+r*math.cos(yaw+an))/RES); cy=int((y+r*math.sin(yaw+an))/RES)
                    if G[cy,cx]: pts+=[round(r*math.cos(an)*100), round(r*math.sin(an)*100)]; break
            out.append([round(t,3),dict(k='scan',p=r3((x,y,yaw)),pts=pts)])
        t+=.1
json.dump(out,open('replay.json','w'),separators=(',',':'))
assert sum(q['k']=='scan' for _,q in out)>100
print(len(out),'messages',round(t),'s')
