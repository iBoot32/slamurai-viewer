# Packs a page and the recorded drive into one file that works without the server. Holds the home map: keep it private.
# python pack.py            makes the page served at / and the first two versions. Older versions: backup/
import json
PAGES={'robot':('../index.html','robot_replay.html','Robot','Large 3D view from behind the robot, a flat map you can drag larger, joystick and turn bar.'),
       'original':('../backup/index_two_panels.html','robot_replay_original.html','Robot 1 original','Flat map with a small 3D view beside it, joystick and turn bar.'),
       'first':('../backup/index_first.html','robot_replay_first.html','Robot 0 first','The first page: flat map, small window with the whole map or 3D, joystick and turn bar.')}
shim=open('replay.js',encoding='utf-8').read(); a="Promise.all(['replay','scan'].map(f=>fetch('/replay/'+f+'.json').then(r=>r.json())))"; assert shim.count(a)==1
R=json.load(open('replay.json')); scan=open('scan.json').read()
for name,(src,out,title,about) in PAGES.items():
    s=open(src,encoding='utf-8').read(); r=R; extra=''
    if name!='robot':        # this page also draws the local costmap, which the recording has only as 'field', and no scan mode
        r=[]; extra='' if name=='original' else "var cells=new Map(), been=[], trail=[], path, clear, fresh, mode='nav';\n"
        for t,m in R:
            r.append([t,m])
            if m['k']=='field': r.append([t,dict(m,k='cost')])
        i=s.index('<script>'); j=i
    else: i=s.index("<script>if(new URLSearchParams"); j=s.index('\n',i)
    data='[%s,%s]'%(json.dumps(r,separators=(',',':')),scan if name=='robot' else '[]'); assert '</' not in data
    s=s[:i]+'<script>\nconst DATA='+data+';\nlet KEEP_={}; try{ KEEP_=localStorage; KEEP_.length; }catch(e){ KEEP_={}; }\n'+extra+shim.replace(a,'Promise.resolve(DATA)')+'</script>\n'+s[j:].replace('localStorage','KEEP_')
    for l in ('<link rel="icon" href="/icon.png">','<link rel="apple-touch-icon" href="/icon.png">','<link rel="manifest" href="/app.webmanifest">'): s=s.replace(l,'')
    assert s.count('<title>Robot</title>')==1
    s=s.replace('<title>Robot</title>','<title>'+title+'</title><meta name="claude:search" content="Control page for a small robot, played from a recorded drive. '+about+'">')
    open(out,'w',encoding='utf-8',newline='\n').write(s); print(out,len(s)//1000,'KB')
