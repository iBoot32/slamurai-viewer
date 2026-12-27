import os
"""Self-check of the safety logic without ROS:  python test_bridge.py"""
import math, sys
from unittest.mock import MagicMock
for m in 'rclpy rclpy.qos action_msgs action_msgs.msg action_msgs.srv geometry_msgs geometry_msgs.msg nav_msgs nav_msgs.msg sensor_msgs sensor_msgs.msg tf2_msgs tf2_msgs.msg'.split(): sys.modules[m] = MagicMock()
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import bridge as B, server
b = B.Bridge.__new__(B.Bridge); out = []
class Tw:
    def __init__(s): s.linear, s.angular = MagicMock(x=0., y=0.), MagicMock(z=0.)
B.Twist = Tw; b.vel_pub = MagicMock(publish=lambda m: out.append((m.linear.x, m.linear.y, m.angular.z)))
b.drive, b.t_drive, b.zeros, b.offsets, b.cmds, b.nav, b.cancel = None, 0., 0, {}, [], 'Driving', MagicMock()
b.hits, b.t_hits, b.blocked, b.lag = B.np.zeros((0, 2)), 0., False, B.WALL_LAG; b.busy, b.steps, b.step = '', [], 0; b.goal, b.stops, b.left, b.own, b.halt = None, [], [], [], False
T = [1000.]; B.time = MagicMock(time=lambda: T[0], monotonic=lambda: T[0])
def cmd(t, **c): b.cmds.append((T[0], dict(c, id='a', t=t)))
def tick(dt=.05): T[0] += dt; out.clear(); b.tick(); return list(out)
cmd(5., k='drive', x=9, y=0, w=9); assert tick() == [(B.V_MAX, 0., B.W_MAX)]                    # limited
assert b.cancel.call_async.called                                                              # the joystick cancels the goal
for _ in range(5): tick()
assert not any(any(v) for _ in range(4) for v in tick())                                        # no new command for 0.3 s: zeros
for _ in range(12): tick()
assert tick() == []                                                                            # then silent, Nav2 can drive
cmd(5.05, k='drive', x=.2, y=0, w=0); assert not any(any(v) for v in tick())                    # an old command after a stall is dropped
cmd(5. + T[0] - 1000., k='drive', x=.2, y=0, w=0); assert tick()[0][0] == .2                    # a fresh one drives
cmd(0, k='stop'); assert tick() == [(0., 0., 0.)]
for bad in (dict(k='drive', x='nan', y=0, w=0), dict(k='drive'), dict(k='goal', x='inf', y=0, a=0), dict(k='goal', x=None, y=0, a=0)): cmd(5. + T[0] - 1000., **bad); assert not any(any(v) for v in tick())
assert server.battery_pct(12.6) == 100 and server.battery_pct(9) == 0 and 40 <= server.battery_pct(11.5) <= 60

# ---- the joystick slides along walls
import numpy as np
wall = np.array([[B.HULL + .01, y] for y in np.linspace(-.2, .2, 41)])                          # a wall 1 cm in front
assert B.slide(.3, 0., wall, 0.)[0] < .01                                                      # into it: stopped
x, y = B.slide(.2, .2, wall, 0.); assert x < .01 and .15 < y <= .2                             # at an angle: slides along
assert B.slide(0., .3, wall + [.02, 0.], 0.) == (0., .3) and B.slide(-.3, 0., wall, 0.) == (-.3, 0.)      # along and away: unchanged
assert B.slide(.3, 0., wall + [.4, 0.], 0.) == (.3, 0.)                                       # 41 cm away: full speed
assert .1 < B.slide(.3, 0., wall + [.15, 0.], 0.)[0] < .2                                       # 16 cm away: already braking
assert B.slide(.05, 0., wall + [.07, 0.], 0.) == (.05, 0.)                                     # slow may come closer
side = np.array([[x, B.HULL + .01] for x in np.linspace(-.2, .2, 41)])
assert np.hypot(*B.slide(.2, .2, np.vstack([wall, side]), 0.)) < .03                           # corner: stopped
rng = np.random.default_rng(1)                                                                # a noisy wall on the left, driving along it
for gap in (0., .01, .02):
    for _ in range(200):
        ys = np.arange(-.3, .3, .004); w = np.stack([ys, B.HULL + gap + rng.normal(0, .008, len(ys))], 1); x, y = B.slide(.3, 0., w, 0.)
        assert x > .28 and -.04 < y <= .001, (gap, x, y)                                          # keeps going, hardly pushed away
assert B.slide(.3, 0., wall, 1.) == (.3, 0.)                                                   # old scan: no effect

# ---- switch between navigation and scan, with a made-up process table
import json, os, tempfile, types, numpy as np
B.time = MagicMock(time=lambda: T[0], monotonic=lambda: T[0], sleep=lambda d: later(d), strftime=lambda f: 'scan_x')
W = B.WS = tempfile.mkdtemp(); L = W + '/install/slamurai_nav/share/slamurai_nav/launch'; os.makedirs(L); table, stubborn, log = {}, set(), []
due, told = [None], []                                                                         # the first map and position come 10 s after the programs
def later(d):
    T[0] += d
    if due[0] and T[0] >= due[0]: due[0] = None; b.raw, b.tf = m, {'odom': (0., 0., 0.), 'base_footprint': (0., 0., 0.)}
def begin_programs(mode, args, env=None):
    log.append((mode, args)); b.on_map(m if mode == 'nav' else None); assert not table                                                  # never two at once
    if fail: return types.SimpleNamespace(poll=lambda: 1)
    due[0] = T[0] + 10 if maps_come else None
    table.update({1: ['python3', '/bin/ros2', 'launch', 'slamurai_nav', B.LAUNCH[mode]] + args, 2: ['python3', '/x/lib/slamurai_nav/main.py']}); return types.SimpleNamespace(poll=lambda: None)
def kill(pids, s):
    for p in pids:
        if p in stubborn: continue
        table.pop(p, None)
        if p == 1 and 2 not in stubborn: table.pop(2, None)
B.processes = lambda: list(table.items()); B.signal_all = kill; B.start_programs = begin_programs; B.send = lambda **d: told.append((T[0], d)); fail = False; maps_come = True; b.tf = {}
B.threading = MagicMock(Thread=lambda target, args: types.SimpleNamespace(start=lambda: target(*args)))
m = types.SimpleNamespace(data=[-1, 0, 100, 0, 0, 100], info=types.SimpleNamespace(width=3, height=2, resolution=.05, origin=types.SimpleNamespace(position=types.SimpleNamespace(x=-1.5, y=2.))))
b.mode, b.note, b.raw, b.last_map, b.leaving = None, '', None, 0., False; maps = []; b.grid = lambda k, q: maps.append(q)
open(L + '/slamurai_launch.py', 'w').write('old'); b.begin('scan'); assert 'update' in b.note and not log                      # robot without its update: refused
open(L + '/slamurai_launch.py', 'w').write('map_in_use'); begin_programs('nav', ['safety:=true']); table[9] = ['python3', '/x/lib/slamurai_nav/nav2_tuner.py']; b.look(); assert b.mode == 'nav'
table_keep = table.pop(9); b.begin('scan'); assert b.mode == 'scan' and log[-1] == ('scan', []) and not b.busy and not b.note
q = [(t, d) for t, d in told if d['k'] == 'mode' and d['steps']]; assert [d['step'] for _, d in q] == [0, 1, 2] and told[-1][1]['busy'] == ''      # each step is shown once
assert told[-1][0] - q[-1][0] >= 9                                                              # busy until the first map is there
b.raw = None
b.begin('save'); assert 'no new map' in b.note and b.mode == 'scan'
b.raw = m; b.begin('save'); assert b.mode == 'nav' and log[-1] == ('nav', ['safety:=true'])                                    # comes back the way it was started
assert maps[-1] is m                                                                          # a map that comes while navigation starts is shown
y = open(W + '/map_in_use.txt').read().strip(); assert 'origin: [-1.5000, 2.0000, 0]' in open(y).read()
assert open(y[:-4] + 'pgm', 'rb').read() == b'P5\n3 2\n255\n' + bytes([254, 254, 0, 205, 254, 0])                              # top row first
b.begin('scan'); b.begin('nav'); assert b.mode == 'nav' and len(os.listdir(W + '/maps')) == 2                                  # cancel writes nothing
stubborn = {2}; b.begin('scan'); assert 'did not stop' in b.note and log[-1][0] == 'nav'; stubborn = set(); table.clear()       # nothing starts on top of old programs
table[5] = ['/opt/ros/dashing/lib/dwb_controller/dwb_controller']; b.begin('scan'); assert 5 not in table and b.mode == 'scan'      # a controller the tuning window restarted is stopped too
maps_come = False; b.begin('scan'); assert 'no map has come' in b.note and b.mode == 'scan' and not b.busy; b.begin('nav'); assert 'has not found itself' in b.note; maps_come = True
table.clear(); fail = True; b.begin('nav'); assert 'did not start' in b.note and b.mode is None and not b.busy
b.busy = 'x'; cmd(5. + T[0] - 1000., k='drive', x=.2, y=0, w=0); assert not any(any(v) for v in tick())                         # no driving during a switch
# ---- results belong to one goal
b = B.Bridge.__new__(B.Bridge); b.goal, b.nav, b.gid, b.gone, b.planned, b.why = None, 'Idle', 0, None, False, ''; b.stops, b.left, b.own, b.halt = [], [], [], False; b.nogo = []; b.via, b.skipped = False, 0; b.drive = None; b.cancel = MagicMock()
def status(t, s): b.on_status(types.SimpleNamespace(status_list=[types.SimpleNamespace(status=s, goal_info=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=t, nanosec=0)))]))
goal = types.SimpleNamespace(pose=types.SimpleNamespace(position=types.SimpleNamespace(x=1., y=2.), orientation=types.SimpleNamespace(x=0., y=0., z=0., w=1.)))
b.on_goal(goal); status(1, 2); status(1, 6); assert b.nav == 'Failed' and 'no path' in b.why and b.goal is None
b.on_goal(goal); status(1, 6); assert b.nav == 'Idle' and b.goal and not b.why                                                  # the old failure is not shown again
status(2, 2); b.on_goal(goal); status(2, 5); assert b.goal and b.nav == 'Driving'                                               # a replaced goal does not clear the new one
status(3, 2); b.on_plan(types.SimpleNamespace(poses=[])); status(3, 6); assert 'stuck' in b.why and b.gid == 3000
# ---- a list of stops
P = lambda x: types.SimpleNamespace(pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=0.), orientation=types.SimpleNamespace(x=0., y=0., z=0., w=1.)))
b.tf, b.start, b.nogo, b.blocked, b.places, b.via, b.skipped = {}, None, [], False, {}, False, 0; sent = []; b.stamped = lambda m, x, y, a: P(x); b.goal_pub = MagicMock(publish=sent.append); b.offsets = {}; b.t_drive = 0.; b.zeros = 0; b.goal = None; b.nav = 'Idle'; b.busy = ''
def do(k, x=0., **c): b.command(dict(k=k, x=x, y=0., a=0., id='a', t=0., **c), T[0])
def echo(): b.on_goal(sent[-1])
xs = lambda q: [v[0] for v in q]
do('add', 1.); assert len(sent) == 1 and b.goal[0] == 1. and not b.stops                       # nothing under way: a stop is a goal
do('add', 2.); do('add', 3.); do('add', 4.); assert len(sent) == 1 and xs(b.stops) == [2., 3., 4.]
do('drop', 3.); assert xs(b.stops) == [2., 4.]
echo(); assert xs(b.stops) == [2., 4.]                                                         # its own echo keeps the list
status(10, 2); status(10, 4); assert b.goal[0] == 2. and xs(b.stops) == [4.] and b.nav == 'Driving' and len(sent) == 2
status(10, 4); echo(); status(10, 4); assert b.goal[0] == 2. and len(sent) == 2                # the same arrival twice skips nothing
status(11, 2); do('stop'); status(11, 3); status(11, 5); assert not b.goal and not b.stops and xs(b.left) == [2., 4.] and len(sent) == 2      # Stop ends all of it
do('resume'); echo(); assert b.goal[0] == 2. and xs(b.stops) == [4.] and not b.left
status(12, 2); status(12, 6); assert b.nav == 'Failed' and xs(b.left) == [2., 4.] and len(sent) == 3      # a failure does not drive on by itself
do('resume', skip=True); echo(); assert b.goal[0] == 4. and not b.stops
do('stop'); b.cancel.reset_mock(); status(13, 2); assert b.cancel.call_async.called            # Stop before Nav2 took the goal still stops it
status(13, 5); do('goal', 5.); echo(); do('add', 6.); do('goal', 7.); echo(); assert not b.stops and b.goal[0] == 7.      # a plain goal replaces the list
do('add', 8.); b.on_goal(P(9.)); assert not b.stops and b.goal[0] == 9.                        # so does a goal from RViz
status(14, 2); status(14, 4); assert b.nav == 'Arrived' and not b.goal and not b.left
do('goal', 1.); [do('add', 2. + i) for i in range(12)]; assert len(b.stops) == 9
# ---- go back, no-go areas and saved places
B.WS = tempfile.mkdtemp(); told.clear(); B.send = lambda **d: told.append((T[0], d)); at = lambda x: {'odom': (0., 0., 0.), 'base_footprint': (x, 0., 0.)}
do('stop'); b.goal = None; b.tf = at(0.); do('goal', 3.); echo(); assert b.start[0] == 0.
b.tf = at(1.); do('add', 4.); assert b.start[0] == 0.                                           # the list keeps its start
status(20, 2); do('stop'); status(20, 5); b.tf = at(3.); do('back'); echo(); assert b.goal[0] == 0. and b.start[0] == 3. and not b.stops
do('nogo', box=[2., .5, 1., -.5]); assert b.nogo == [[1., -.5, 2., .5]] and B.load('nogo')['default'] == b.nogo      # corners in any order, saved
b.tf = at(0.); b.cancel.reset_mock(); status(21, 2); b.guard([(0., 0.), (.5, 0.)]); assert not b.cancel.call_async.called
b.guard([(0., 0.), (.9, 0.)]); assert b.cancel.call_async.called and told[-1][1]['k'] == 'alert'      # the body would touch the box
b.halt = False; b.tf = at(1.5); b.cancel.reset_mock(); b.guard([(1.5, 0.), (3., 0.)]); assert not b.cancel.call_async.called      # already inside: may leave
do('nogo', at=[1.5, 0.]); assert b.nogo == [] and B.load('nogo')['default'] == []
mark = lambda name, **c: b.command(dict(k='mark', name=name, id='a', t=0., **c), T[0])
do('stop'); b.goal = None; b.stops = []; b.tf = at(2.); mark(name=' kitchen '); assert b.places == {'kitchen': [[2., 0., 0.]]}      # idle: where it is
do('goal', 3.); echo(); do('add', 4.); mark(name='round'); assert xs(b.places['round']) == [3., 4.] and B.load('places')['default'] == b.places
do('goal', 9.); echo(); do('run', name='round'); echo(); assert b.goal[0] == 3. and xs(b.stops) == [4.]
mark(name='  '); [mark(name=str(i)) for i in range(20)]; assert len(b.places) == 12
b.places = {}; mark(name='door', x=5., y=0., a=1.); assert b.places == {'door': [[5., 0., 1.]]}
b.places['kitchen'] = [[2., 0., 0.]]; do('forget', name='kitchen'); assert 'kitchen' not in b.places; do('run', name='gone'); assert b.goal[0] == 3.
do('stop'); b.goal = None; b.tf = at(0.); line = [[.1 * i, 0.] for i in range(1, 8)]; sent.clear()
b.command(dict(k='route', pts=line, id='a', t=0.), T[0]); echo(); status(30, 2); b.state(); assert len(sent) == 2 and b.goal[0] == .2      # first point is near: on to the next
d = told[-1][1]; assert d['stops'] == [] and [q[0] for q in d['route']] == [.3, .4, .5, .6, .7]      # hidden stops, the line is sent whole
b.tf = at(.45); [b.state() for _ in range(8)]; assert abs(b.goal[0] - .7) < 1e-6 and not b.stops
do('goal', 2.); assert not b.via; do('route', pts=[[0, 0]]); do('route', pts=[[0, 'nan'], [1, 1]]); assert b.goal[0] == 2.
do('stop'); b.goal = None; b.stops = []; b.tf = at(0.); b.skipped = 0; b.command(dict(k='route', pts=[[2. + i, 0.] for i in range(6)], id='a', t=0.), T[0]); echo()
for i in range(3): sent_k = B.send; seen = []; B.send = lambda **m: seen.append(m); status(40 + i, 2); status(40 + i, 6); B.send = sent_k; echo(); assert b.goal[0] == 3. + i and not any(m['k'] == 'plan' for m in seen)                # a point with no way to it is skipped
status(43, 2); status(43, 6); assert not b.goal and b.left                                                # the fourth in a row ends it
G = lambda m: '[nice-13] [global_localize +3.4s] ' + m
seen = [G('started, waiting for /map and /scan'), '[amcl] noise', G('try 1: 10 scans ready, searching')]
assert B.loc_status(seen) == (2, 'Searching the map', None)
seen.append(G('try 1: search 3.3s, ok: x 1.200 y -0.500 yaw 1.571 | inlier 0.96')); assert B.loc_status(seen) == (3, 'Checking the match', [1.2, -.5, 1.571])
assert B.loc_status(seen + [G('try 2: check 0.2 s, candidate not confirmed, searching again')])[2] is None
assert B.loc_status(seen + [G('published /initialpose 1 of 5'), G('AMCL pose agrees 0.3 s after publish')])[:2] == (5, 'Position found')
def crash(v, wall, true=None, lag_true=0.25, decel=0.55):
    """drives at full stick into wall points (world), with the real delay and motor braking; returns the smallest gap to the body"""
    pos, vel, sent, low = B.np.zeros(2), B.np.zeros(2), [B.np.zeros(2)] * int(lag_true / 0.05), 9.
    for i in range(400):
        rel = wall - pos; near = rel[B.np.hypot(*rel.T) < B.HULL + 0.4]
        sent.append(B.np.array(B.slide(v[0], v[1], near, 0.1, B.WALL_LAG) if len(near) else v)); goal = sent.pop(0)
        step = goal - vel; vel = vel + step * min(1, decel * 0.05 / max(B.np.linalg.norm(step), 1e-9)); pos = pos + vel * 0.05
        low = min(low, B.np.hypot(*((wall if true is None else true) - pos).T).min() - B.HULL)
    return low, pos
ys = B.np.linspace(-1.5, 8, 1900); flat = B.np.stack([B.np.full(1900, 1.0), ys], 1)
noisy = flat + B.np.random.RandomState(1).normal(0, 0.008, flat.shape) * [1, 0]
for wall in (flat, noisy):
    for v, late in ((v, late) for v in ((0.3, 0.), (0.21, 0.21), (0.05, 0.)) for late in (0.25, 0.35, 0.45)):      # late = the real delay, unknown
        low, pos = crash(v, wall, flat, lag_true=late, decel=0.4); assert low > 0.0, (v, late, low)
    assert crash((0.3, 0.), wall, flat)[0] < 0.1                                   # and it still gets right up to the wall
    assert crash((0.21, 0.21), wall)[1][1] > 1.0                               # along the wall it keeps going
edge = B.np.stack([B.np.linspace(0.8, 1.6, 120), B.np.full(120, 0.1)], 1)      # the end of a thin panel, its face going away from the robot
assert crash((0.3, 0.), edge)[0] > 0.0, crash((0.3, 0.), edge)[0]
b.vel_pub = MagicMock(publish=lambda m: out.append((m.linear.x, m.linear.y, m.angular.z))); b.nogo = []; b.cmds = []; b.zeros, b.lag = 0, B.WALL_LAG; b.hits = B.np.array([[B.HULL + .01, y] for y in B.np.linspace(-.2, .2, 41)]); b.t_hits = T[0] - .4; b.drive, b.t_drive = (.3, 0., 1.5), T[0]; out.clear(); b.tick()
assert out[-1][2] == 1.5 and abs(out[-1][1]) > .01                             # turned .6 rad since the scan: the wall is off to one side now
b.offsets, b.cmds, b.drive, b.busy = {}, [], None, ''; wall = [1000.]; B.time = MagicMock(time=lambda: wall[0], monotonic=lambda: T[0])      # the robot's clock jumps an hour (network time)
b.command(dict(k='beat', id='p', t=0.), T[0]); wall[0] += 3600; T[0] += 1; b.cmds = [(T[0], dict(k='drive', x=.1, y=0, w=0, id='p', t=1.))]; b.tick(); assert b.drive
print('ok')
# ---- camera
import base64, io
from PIL import Image as Picture
ns = types.SimpleNamespace; quat = lambda x, y, z, w: ns(x=x, y=y, z=z, w=w)
def link(parent, child, x, y, z, q=(0, 0, 0, 1)): return ns(header=ns(frame_id=parent), child_frame_id=child, transform=ns(translation=ns(x=x, y=y, z=z), rotation=quat(*q)))
b = B.Bridge.__new__(B.Bridge); b.links, b.past, b.colour, b.depth, b.K, b.t_pic = {}, [(9.0, (5., 5., 0.)), (10.0, (1., 2., .5))], None, None, None, 0.0; got = []; b.cam_until = 1e12; B.send = lambda **d: got.append(d)
b.on_static(ns(transforms=[link('camera_link', B.CAM_FRAME, 0, -.059, 0, (-.5, .5, -.5, .5)), link('base_link', 'camera_link', .155, .0475, .1017)])); assert B.chain(b.links, B.CAM_FRAME) is None      # a missing link
b.on_static(ns(transforms=[link('base_footprint', 'base_link', 0, 0, .063)])); T4 = B.chain(b.links, B.CAM_FRAME)
assert np.allclose(T4.dot([-.3, .1, 2, 1])[:3], [2.155, .2885, .0647])                          # left of the picture = left of the robot, low = low, 2 m deep = 2 m ahead
W4, H4 = 424, 240; Z = np.zeros((H4, W4), '<u2'); Z[:, :] = 3000; Z[3, 9] = 1234; pix = np.zeros((H4, W4, 3), 'u1'); pix[:, :W4 // 2] = (200, 30, 30)
head = ns(stamp=ns(sec=10, nanosec=20000000)); b.on_info(ns(k=[212., 0, 212, 0, 211., 120, 0, 0, 1])); depth = ns(header=head, encoding='16UC1', width=W4, height=H4, step=W4 * 2, data=Z.tobytes())
b.on_depth(depth); assert not got                                                               # no colour picture yet
b.on_colour(ns(header=head, encoding='rgb8', width=W4, height=H4, step=W4 * 3, data=pix.tobytes())); assert len(got) == 1; b.on_depth(depth); assert len(got) == 1; c = got.pop()      # one picture per pair
g4 = np.frombuffer(base64.b64decode(c['z']), '<u2').reshape(c['gh'], c['gw']); assert g4.shape == (40, 71) and g4[0, 1] == 1234 and c['p'] == [1., 2., .5]      # the pose of that moment
left = Picture.open(io.BytesIO(base64.b64decode(c['jpg']))).getpixel((50, 100)); assert left[0] > 150 > left[2]                                                     # red stays red
# started only when plugged in, stopped when no page looks, by force if Ctrl+C does not help
class Proc:
    pid = 77; done = None
    def poll(self): return self.done
P = Proc(); kills = []; had = []; clock = [100.0]; B.plugged = lambda: bool(had); B.processes = lambda: []; B.time = ns(time=lambda: clock[0], monotonic=lambda: clock[0], sleep=lambda s: None); B.WS = '.'
B.subprocess = ns(Popen=lambda *a, **k: P, DEVNULL=None); B.os = ns(path=ns(join=lambda *a: os.devnull), killpg=lambda p, s: kills.append(s)); B.signal = ns(SIGINT='int', SIGKILL='kill')
b.n = ns(create_subscription=lambda *a, **k: a[1], destroy_subscription=lambda s: None); b.cam_subs, b.cam_proc, b.cam_look, b.cam_end, b.cam_until = [], None, 0.0, 0.0, 102.5
b.camera(); assert got.pop()['note'].startswith('No camera') and b.cam_proc is None and len(b.cam_subs) == 3
had.append(1); clock[0], b.cam_until = 106, 108; b.camera(); assert b.cam_proc is P; b.camera(); assert not kills
clock[0] = 109; b.camera(); b.camera(); assert kills == ['int']; clock[0] = 115; b.camera(); assert kills == ['int', 'kill']; P.done = 0; b.camera(); assert b.cam_proc is None
# unraw reads the bytes ROS sends for a picture
import struct
def cdr(frame, enc, w, h, data):
    b = bytearray(struct.pack('<4xII', 7, 500000000))
    def text(t): b.extend(bytes(-len(b) % 4)); b.extend(struct.pack('<I', len(t) + 1) + t + b'\0')
    text(frame); b.extend(bytes(-len(b) % 4)); b.extend(struct.pack('<II', h, w)); text(enc); b.append(0); b.extend(bytes(-len(b) % 4)); b.extend(struct.pack('<II', len(data) // h, len(data))); return bytes(b) + data
for name in (b'a', b'ab', b'camera_color_optical_frame'):
    m = B.unraw(cdr(name, b'rgb8', 4, 2, bytes(range(24)))); assert (B.stamp(m.header), m.width, m.height, m.encoding, m.step, bytes(m.data)) == (7.5, 4, 2, 'rgb8', 12, bytes(range(24)))
print('camera ok')
