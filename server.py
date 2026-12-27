"""Robot web page:  python server.py   then open the printed address on the PC or phone.

The robot side (bridge.py) is started over ssh while a page is open, so the robot opens no port and has no extra load otherwise."""
import json, os, secrets, socket, subprocess, sys, threading, time
import tornado.ioloop, tornado.web, tornado.websocket, tornado.locks

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, 'web')
HOST, PORT = 'nvidia@tegra-ubuntu.local', 8090
DOMAIN = sys.argv[sys.argv.index('--domain') + 1] if '--domain' in sys.argv else '0'       # ROS_DOMAIN_ID, only for tests
KINDS = {'beat', 'drive', 'stop', 'goal', 'add', 'drop', 'resume', 'pose', 'scan', 'save', 'nav', 'back', 'nogo', 'mark', 'forget', 'run', 'route'}
# Resting voltage of one LiPo cell (V, %): typical table, the same as robot_dashboard. 3S pack. Reads low while driving.
CELL = [(4.20, 100), (4.15, 95), (4.11, 90), (4.08, 85), (4.02, 80), (3.98, 75), (3.95, 70), (3.91, 65), (3.87, 60), (3.85, 55), (3.84, 50),
        (3.82, 45), (3.80, 40), (3.79, 35), (3.77, 30), (3.75, 25), (3.73, 20), (3.71, 15), (3.69, 10), (3.61, 5), (3.27, 0)]

def battery_pct(pack):
    v = pack / 3
    if v >= CELL[0][0]: return 100
    for (v1, p1), (v2, p2) in zip(CELL, CELL[1:]):
        if v >= v2: return round(p2 + (p1 - p2) * (v - v2) / (v1 - v2))
    return 0

class Robot:
    """one ssh session, shared by all open pages"""
    def __init__(self, loop): self.loop, self.pages, self.last, self.proc, self.up = loop, set(), {}, None, False

    def join(self, page):
        self.pages.add(page)
        for m in self.last.values(): page.put(m)
        page.put({'k': 'link', 'up': self.up})
        if self.proc is None: self.proc = 'starting'; threading.Thread(target=self.run, daemon=True).start()

    def leave(self, page):
        self.pages.discard(page)
        self.loop.call_later(30, self.hang_up)              # a reload or a short look away keeps the link

    def hang_up(self):
        if not self.pages and hasattr(self.proc, 'stdin'):
            try: self.proc.stdin.close()                    # the bridge stops the robot if it was driving, then exits
            except OSError: pass

    def run(self):
        ros = 'source /opt/ros/dashing/setup.bash; export ROS_DOMAIN_ID=%s; exec python3 -u -c "import sys,json;exec(json.loads(sys.stdin.readline()))"' % DOMAIN
        while self.pages:
            p = subprocess.Popen(['ssh', '-o', 'BatchMode=yes', '-o', 'ClearAllForwardings=yes', '-o', 'ConnectTimeout=8', '-o', 'ServerAliveInterval=2', '-o', 'ServerAliveCountMax=3', HOST, ros],
                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1, encoding='utf-8')
            self.proc = p
            try:
                p.stdin.write(json.dumps(open(os.path.join(HERE, 'bridge.py'), encoding='utf-8').read()) + '\n'); p.stdin.flush()
                for line in p.stdout:
                    try: m = json.loads(line)
                    except ValueError: continue
                    self.loop.add_callback(self.show, m)
            except OSError: pass
            p.kill(); self.loop.add_callback(self.show, None)
            time.sleep(1.5)
        self.proc = None
        if self.pages: self.loop.add_callback(self.restart)  # a page opened just now

    def restart(self):
        if self.proc is None and self.pages: self.proc = 'starting'; threading.Thread(target=self.run, daemon=True).start()

    def show(self, m):
        up = m is not None
        if up != self.up:
            self.up = up
            for p in self.pages: p.put({'k': 'link', 'up': up})
        if not up: self.last = {k: v for k, v in self.last.items() if k == 'map'}; return
        if m['k'] == 'health': m['bat'] = None if m['vin'] is None else battery_pct(m['vin'])
        if m['k'] != 'alert': self.last[m['k']] = m       # an alert is shown once, not to pages that open later
        for p in self.pages: p.put(m)

    def send(self, m):
        if self.up:
            try: self.proc.stdin.write(json.dumps(m) + '\n'); self.proc.stdin.flush()
            except (OSError, ValueError, AttributeError): pass

class Page(tornado.web.RequestHandler):
    def get(self): self.set_header('Cache-Control', 'no-store'); self.write(open(os.path.join(WEB, 'index.html'), encoding='utf-8').read())

class File(tornado.web.RequestHandler):               # icon and name for the phone's home screen
    def get(self, name): self.set_header('Content-Type', 'image/png' if name == 'icon.png' else 'application/manifest+json'); self.write(open(os.path.join(WEB, name), 'rb').read())

class Static(tornado.web.StaticFileHandler):          # no-store, so a phone never runs old scripts with a new page
    def set_extra_headers(self, path): self.set_header('Cache-Control', 'no-store')

class Socket(tornado.websocket.WebSocketHandler):     # no login: use on a trusted network only; tornado refuses pages of other sites by itself
    def open(self):
        self.set_nodelay(True); self.box, self.ready, self.live, self.id = {}, tornado.locks.Event(), True, secrets.token_hex(4)
        self.robot = self.application.robot; self.robot.join(self); tornado.ioloop.IOLoop.current().spawn_callback(self.pump)
    def put(self, m): self.box[m['k']] = m; self.ready.set()     # a slow phone gets only the newest message of each kind
    async def pump(self):
        while self.live:
            await self.ready.wait(); self.ready.clear(); box, self.box = self.box, {}
            for m in box.values():
                try: await self.write_message(json.dumps(m))
                except tornado.websocket.WebSocketClosedError: return
    def on_message(self, text):
        try: m = json.loads(text)
        except ValueError: return
        if isinstance(m, dict) and m.get('k') in KINDS:
            m['id'] = self.id; self.robot.send(m)
            self.driving = m['k'] == 'drive' and any(m.get(a) for a in 'xyw') or (getattr(self, 'driving', False) and m['k'] == 'beat')
    def on_close(self):
        self.live = False; self.ready.set()
        if getattr(self, 'driving', False): self.robot.send({'k': 'stop'})
        self.robot.leave(self)

def main():
    app = tornado.web.Application([('/', Page), ('/ws', Socket), ('/(icon.png|app.webmanifest)', File), ('/(style.css|js/.*)', Static, {'path': WEB}), ('/replay/(.*)', tornado.web.StaticFileHandler, {'path': os.path.join(HERE, 'replay')})], websocket_ping_interval=5, websocket_ping_timeout=5, websocket_max_message_size=4096)
    app.robot = Robot(tornado.ioloop.IOLoop.current()); app.listen(PORT)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s: s.connect(('192.0.2.1', 9)); ip = s.getsockname()[0]     # sends nothing, only picks the Wi-Fi address
    print('PC:     http://localhost:%d\nphone:  http://%s:%d   (same Wi-Fi)' % (PORT, ip, PORT), flush=True)
    tornado.ioloop.IOLoop.current().start()

if __name__ == '__main__': main()
