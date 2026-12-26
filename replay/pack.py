# Packs the page and the recording into one file, robot_replay.html, that works without the server.
# python pack.py      A real recording holds the home map: keep that file private.
import json, re
R=json.load(open('replay.json')); scan=open('scan.json').read()
s=open('../web/index.html',encoding='utf-8').read()
read=lambda f: open('../web'+f,encoding='utf-8').read()
shim=open('replay.js',encoding='utf-8').read(); a="Promise.all(['replay','scan'].map(f=>fetch('/replay/'+f+'.json').then(r=>r.json())))"; assert shim.count(a)==1
data='[%s,%s]'%(json.dumps(R,separators=(',',':')),scan); assert '</' not in data
code=''.join(read(f) for f in re.findall(r'<script src="(/js/[^"]+)"></script>',s))
s=s.replace('<link rel="stylesheet" href="/style.css">','<style>\n'+read('/style.css')+'</style>')
i=s.index("<script>if(new URLSearchParams")
s=s[:i]+'<script>\nconst DATA='+data+';\nlet KEEP_={}; try{ KEEP_=localStorage; KEEP_.length; }catch(e){ KEEP_={}; }\n'+shim.replace(a,'Promise.resolve(DATA)')+'</script>\n<script>\n'+code.replace('localStorage','KEEP_')+'</script></body></html>\n'
for l in ('<link rel="icon" href="/icon.png">','<link rel="apple-touch-icon" href="/icon.png">','<link rel="manifest" href="/app.webmanifest">'): s=s.replace(l,'')
open('robot_replay.html','w',encoding='utf-8',newline='\n').write(s); print('robot_replay.html',len(s)//1000,'KB')
