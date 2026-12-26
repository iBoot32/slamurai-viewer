"""Switching between navigation and scan with real processes and a stand-in for ros2. Run it on the robot while navigation is off:  python3 test_switch.py"""
import os, sys, tempfile, time, signal, subprocess, types
from unittest.mock import MagicMock
for m in 'rclpy rclpy.qos action_msgs action_msgs.msg action_msgs.srv geometry_msgs geometry_msgs.msg nav_msgs nav_msgs.msg sensor_msgs sensor_msgs.msg tf2_msgs tf2_msgs.msg'.split(): sys.modules[m] = MagicMock()
try: import numpy
except ImportError: sys.modules['numpy'] = MagicMock(); numpy = None
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import bridge as B
if B.launches() or B.leftovers(): sys.exit('Robot programs are running. This test would stop them.')
W = B.WS = tempfile.mkdtemp(); L = W + '/install/slamurai_nav/share/slamurai_nav/launch'; os.makedirs(L); os.makedirs(W + '/bin'); os.makedirs(W + '/lib/slamurai_nav')
open(W + '/lib/slamurai_nav/main.py', 'w').write('import time,signal\nsignal.signal(signal.SIGINT, signal.SIG_IGN) if __import__("sys").argv[1:]==["stubborn"] else None\ntime.sleep(300)')
open(W + '/bin/ros2', 'w').write('#!/usr/bin/env python3\nimport subprocess,sys,time\np=subprocess.Popen(["python3","%s/lib/slamurai_nav/main.py"])\ntry: time.sleep(300)\nexcept KeyboardInterrupt: time.sleep(1); p.terminate(); p.wait()\n' % W); os.chmod(W + '/bin/ros2', 0o755)
open(W + '/install/setup.bash', 'w').write('export PATH=%s/bin:$PATH\n' % W); open(L + '/slamurai_launch.py', 'w').write('old')
out = []; B.send = lambda **d: out.append(d); B.save_map = lambda m, n: out.append({'saved': m})
b = B.Bridge.__new__(B.Bridge); b.mode, b.busy, b.note, b.raw, b.nav, b.drive, b.zeros, b.leaving, b.last_map = None, '', '', None, 'Idle', None, 0, False, 0.
def go(k):
    b.begin(k)
    assert B.wait(lambda: not b.busy, 40)
def modes(): return [(m, a) for _, m, a in B.launches()]
try:
    go('scan'); assert 'update' in b.note and modes() == []                             # robot without the update: refused
    open(L + '/slamurai_launch.py', 'w').write('map_in_use')
    os.environ['MARK'] = 'terminal'; assert B.start_programs('nav', ['safety:=true']); os.environ.pop('MARK'); assert modes() == [('nav', ['safety:=true'])] and len(B.leftovers()) == 1
    stray = subprocess.Popen(['python3', W + '/lib/slamurai_nav/main.py', 'stubborn']); time.sleep(.5)      # as the tuning window leaves behind
    import threading; threading.Thread(target=stray.wait, daemon=True).start()
    go('scan'); assert modes() == [('scan', [])] and len(B.leftovers()) == 1 and b.mode == 'scan', (modes(), b.note)
    go('save'); assert modes() == [('scan', [])] and 'no new map' in b.note               # nothing to save yet
    b.raw = 'M'; go('save'); assert {'saved': 'M'} in out and modes() == [('nav', ['safety:=true'])] and len(B.leftovers()) == 1 and b.mode == 'nav'
    assert B.environment(B.launches()[0][0]).get('MARK') == 'terminal'                    # the same settings as before
    open(W + '/bin/ros2', 'w').write('#!/bin/sh\nexit 1\n'); go('scan'); assert modes() == [] and 'did not start' in b.note and b.mode is None
    print('ok')
finally: B.stop_programs()
