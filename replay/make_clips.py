# Renders the recorded drive as vertical 1080x1920 clips, picture by picture with its own clock, so nothing stutters.
# python make_clips.py [name ...]      needs: pip install websocket-client imageio-ffmpeg, and Edge. The clips show the home map.
import sys, json, base64, subprocess, tempfile, time, urllib.request, websocket, imageio_ffmpeg
FPS=30; EDGE=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe'
CLEAN="#stop,#tools,#hint,#bar,#panel,#joy,#turn{display:none!important}body{display:block!important}#main{height:100%}#nav{font-size:30px}#eta{font-size:18px}header{padding:56px 26px 40px!important}"
CLIPS={'original':('robot_replay_original.html',"$('swap').click();",''),'full3d':('robot_replay.html','',CLEAN),'simple':('robot_replay.html','Z=440; size();','')}      # name: page, setup, extra css
FROM,TO=5,39      # s in the recording, 34 s of driving
CLOCK="""(()=>{ let vt=1000, id=0; const T=[]; performance.now=()=>vt; window.requestAnimationFrame=()=>0; window.setInterval=(f,ms)=>{ T.push({f,ms,at:vt+ms}); return ++id; };
window.STEP=ms=>{ const end=vt+ms; for(;;){ const q=T.filter(q=>q.at<=end).sort((a,b)=>a.at-b.at)[0]; if(!q) break; vt=q.at; q.at+=q.ms; q.f(); } vt=end; frame(); }; })()"""
p=subprocess.Popen([EDGE,'--headless=new','--remote-debugging-port=9333','--remote-allow-origins=*','--no-first-run','--hide-scrollbars','--user-data-dir='+tempfile.mkdtemp(),'about:blank'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
try:
    for _ in range(50):
        try: tabs=json.load(urllib.request.urlopen('http://127.0.0.1:9333/json')); break
        except OSError: time.sleep(.2)
    ws=websocket.create_connection([t for t in tabs if t['type']=='page'][0]['webSocketDebuggerUrl'],max_size=None); n=0
    def call(method,**a):
        global n; n+=1; ws.send(json.dumps({'id':n,'method':method,'params':a}))
        while True:
            m=json.loads(ws.recv())
            if m.get('id')==n:
                if 'error' in m or m['result'].get('exceptionDetails'): raise SystemExit(str(m)[:600])
                return m['result']
    js=lambda s: call('Runtime.evaluate',expression=s,awaitPromise=True,returnByValue=True)['result'].get('value')
    call('Page.enable'); call('Emulation.setDeviceMetricsOverride',width=405,height=720,deviceScaleFactor=8/3,mobile=False); call('Page.addScriptToEvaluateOnNewDocument',source=CLOCK)
    for name in sys.argv[1:] or CLIPS:
        page,setup,css=CLIPS[name]; call('Page.navigate',url='http://localhost:8090/replay/'+page); time.sleep(4)
        js("document.head.insertAdjacentHTML('beforeend','<style>%s</style>'); dispatchEvent(new Event('resize')); %s jump(%f); for(let i=0;i<75;i++) STEP(20); 1"%(css,setup,FROM-1.5))
        ff=subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(),'-y','-loglevel','error','-f','image2pipe','-c:v','mjpeg','-r',str(FPS),'-i','-','-threads','4','-c:v','libx264','-crf','17','-pix_fmt','yuv420p','-vf','scale=1080:1920:out_color_matrix=bt709:out_range=tv','-colorspace','bt709','-color_primaries','bt709','-color_trc','bt709','-movflags','+faststart',name+'_1x.mp4'],stdin=subprocess.PIPE)
        for i in range((TO-FROM)*FPS):
            js('STEP(%f);1'%(1000/FPS)); ff.stdin.write(base64.b64decode(call('Page.captureScreenshot',format='jpeg',quality=95)['data']))
        ff.stdin.close(); ff.wait(); print(name,'done',flush=True)
        subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(),'-y','-loglevel','error','-i',name+'_1x.mp4','-vf','setpts=PTS/2','-r',str(FPS),'-threads','4','-c:v','libx264','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',name+'_2x.mp4'],check=True)
finally: p.terminate()
