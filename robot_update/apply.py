"""One small robot change that Scan needs: navigation starts with the map named in ~/ros2-ws/map_in_use.txt, if there is one.
Run from the PC:  ssh nvidia@tegra-ubuntu.local python3 - < robot_update/apply.py     Undo a new map: delete map_in_use.txt on the robot."""
import os, shutil, subprocess, sys
ws = os.path.expanduser('~/ros2-ws'); f = ws + '/SLAMurai/autonav/nav/launch/slamurai_launch.py'; s = open(f).read()
old = "    map_path = os.path.join(slamurai_nav_share_dir, 'maps', 'scan_20261018.yaml')\n"
new = old + """    in_use = os.path.expanduser('~/ros2-ws/map_in_use.txt')            # written when a scan is saved on the robot web page
    if os.path.exists(in_use) and os.path.exists(open(in_use).read().strip()):
        map_path = open(in_use).read().strip()
"""
if 'map_in_use' in s: print('source already done')
else:
    if s.count(old) != 1: sys.exit('slamurai_launch.py is not as expected, nothing changed')
    shutil.copy2(f, f + '.bak_scan'); open(f, 'w').write(s.replace(old, new))
sys.exit(subprocess.call(['bash', '-c', 'cd %s && source /opt/ros/dashing/setup.bash && colcon build --packages-select slamurai_nav && grep -c map_in_use install/slamurai_nav/share/slamurai_nav/launch/slamurai_launch.py' % ws]))
