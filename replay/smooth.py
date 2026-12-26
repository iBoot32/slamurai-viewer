# Plays the recorded drive in a page with its own clock (60 pictures per second) and measures how evenly things move.
# python smooth.py page.html [...]      server on port 8090 and Edge needed
import sys, json, subprocess, tempfile, time, urllib.request, websocket
sys.argv, pages = ['x'], sys.argv[1:]
src=open('../clips/make_clips.py',encoding='utf-8').read(); CLOCK=src[src.index('CLOCK="""')+9:]; CLOCK=CLOCK[:CLOCK.index('"""')]; EDGE=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe'
RUN="""(()=>{ jump(5); for(let i=0;i<90;i++) STEP(1000/60); const o=[]; let n2=0; const d2=window.draw2d; const has=typeof focus!=='undefined'&&Array.isArray(focus);
 for(let i=0;i<34*60;i++){ const a=performance.real(); STEP(1000/60); const ms=performance.real()-a; o.push([me[0],me[1],me[2],cam,has?focus[0]:me[0],has?focus[1]:me[1],ms]); } return JSON.stringify(o); })()"""
p=subprocess.Popen([EDGE,'--headless=new','--remote-debugging-port=9334','--remote-allow-origins=*','--no-first-run','--user-data-dir='+tempfile.mkdtemp(),'about:blank'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
try:
    for _ in range(50):
        try: tabs=json.load(urllib.request.urlopen('http://127.0.0.1:9334/json')); break
        except OSError: time.sleep(.2)
    ws=websocket.create_connection([t for t in tabs if t['type']=='page'][0]['webSocketDebuggerUrl'],max_size=None); n=0
    def call(method,**a):
        global n; n+=1; ws.send(json.dumps({'id':n,'method':method,'params':a}))
        while True:
            m=json.loads(ws.recv())
            if m.get('id')==n:
                if 'error' in m or m['result'].get('exceptionDetails'): raise SystemExit(str(m)[:600])
                return m['result']
    call('Page.enable'); call('Emulation.setDeviceMetricsOverride',width=390,height=844,deviceScaleFactor=2,mobile=False)
    call('Page.addScriptToEvaluateOnNewDocument',source='performance.real=performance.now.bind(performance);'+CLOCK)
    import numpy as np
    for page in pages:
        call('Page.navigate',url='http://localhost:8090/replay/'+page); time.sleep(3)
        o=np.array(json.loads(call('Runtime.evaluate',expression=RUN,returnByValue=True)['result']['value']))
        def rate(xy): v=np.hypot(*np.diff(xy,axis=0).T)*60; return 'speed med %.2f max %.2f m/s, change per picture p99 %.3f max %.3f m/s'%(np.median(v),v.max(),np.percentile(abs(np.diff(v)),99),abs(np.diff(v)).max())
        c=np.unwrap(o[:,3]); print(page,'\n  robot ',rate(o[:,:2]),'\n  camera',rate(o[:,4:6]),'\n  camera turn max %.2f rad/s'%(abs(np.diff(c)).max()*60),' robot-camera gap max %.2f m'%np.hypot(o[:,0]-o[:,4],o[:,1]-o[:,5]).max(),' work med %.1f p99 %.1f max %.1f ms'%(np.median(o[:,6]),np.percentile(o[:,6],99),o[:,6].max()))
finally: p.terminate()
