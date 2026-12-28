# Runs on the robot. server.py sends this file over ssh: commands come in on stdin, robot data goes out on stdout, one JSON per line.
import sys, os, io, re, glob, json, time, math, base64, signal, threading, subprocess, zlib
import numpy as np, rclpy
from types import SimpleNamespace
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan, Image, CameraInfo
from tf2_msgs.msg import TFMessage

V_MAX, W_MAX = 0.3, 1.5      # m/s as Nav2 drives; rad/s by hand. Full drive plus full turn is 4250 of the firmware's 5000 steps/s
HULL = 0.172                 # m: the body around the lidar
WALL_GAP, WALL_LAG = 0.04, 0.45   # m kept free; s: scan age plus command delay, before the motors start to brake
DECEL = 0.35                 # m/s^2 the robot can brake. The motor firmware ramps down at 0.55 (DECEL_XY), this leaves a margin
NEXT = 0.45                   # m: on a drawn route the next point is taken this early, so the robot does not stop at each one
HOLD = 0.3                   # s: a drive command older than this counts as let go (main.py stops by itself after 0.5 s)
NAV = {1: 'Driving', 2: 'Driving', 3: 'Stopping', 4: 'Arrived', 5: 'Stopped', 6: 'Failed'}

lock = threading.Lock()
def send(**d):
    with lock:
        try: sys.stdout.write(json.dumps(d, separators=(',', ':')) + '\n'); sys.stdout.flush()
        except OSError: pass                                                  # the page is gone, a switch of programs still has to finish

# every time here is time.monotonic(): the robot sets its clock from the network minutes after boot, and that step made every joystick command look old
def fresh(offsets, sender, sent, now):
    """True if the command is not delayed. Clocks differ, so compare with the fastest message of the same sender."""
    d = now - sent
    offsets[sender] = min(offsets.get(sender, d), d)
    return d - offsets[sender] < HOLD

def clamp_drive(x, y, w):
    """limit the speed, keep the direction; None if a value is not a number"""
    x, y, w = float(x), float(y), float(w)
    if not all(math.isfinite(v) for v in (x, y, w)): return None
    k = min(1.0, V_MAX / max(math.hypot(x, y), 1e-9))
    return x * k, y * k, max(-W_MAX, min(W_MAX, w))

def slide(x, y, hits, age, lag=WALL_LAG):
    """takes out the part of the velocity that drives into something near; the part along it stays"""
    if not len(hits) or age > 0.5: return x, y                                 # no fresh scan: the joystick works as without it
    r = np.hypot(hits[:, 0], hits[:, 1]); n = hits / r[:, None]; gap = r - HULL
    todo = np.ones(len(hits), bool)
    for _ in range(8):                                                        # one turn per wall, two or three in a corner
        into = n[:, 0] * x + n[:, 1] * y                                       # speed toward each point
        aside = np.abs(hits[:, 0] * y - hits[:, 1] * x) / max(math.hypot(x, y), 1e-9)      # how far the point is from the line of travel
        top = DECEL * (np.sqrt(lag * lag + 2 * np.maximum(gap - WALL_GAP, 0) / DECEL) - lag)      # fastest approach that still stops in time: v*lag + v^2/2a = gap
        over = todo & (into > top + 0.005) & (aside < HULL + 0.005)      # only what the body would really run into
        if not over.any(): return x, y
        i = int(np.argmin(np.where(over, gap, np.inf)))                        # the nearest first
        N, near = n[i], np.hypot(*(hits - hits[i]).T) < 0.12; todo[i] = False
        if near.sum() >= 5:
            size, axis = np.linalg.eigh(np.cov(hits[near].T))
            if size[0] < 0.15 * size[1] and np.hypot(*(hits - axis[:, 0] * axis[:, 0].dot(hits[i])).T).min() < 0.05:      # and the face really reaches abreast of the robot                                       # the points around it make a line: a wall, push against its face, not against one noisy point
                N = axis[:, 0] if axis[:, 0].dot(hits[i]) > 0 else -axis[:, 0]; todo &= np.abs((hits - hits[near].mean(0)).dot(N)) > 0.03      # one turn for the whole face
        cut = max(N[0] * x + N[1] * y - top[i], 0.0)
        x, y = float(x - cut * N[0]), float(y - cut * N[1])                    # only the part into the wall goes
    return 0.0, 0.0
def yaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2]))
def r3(p): return [round(v, 3) for v in p]

# ---- navigation or scanning: the robot runs one of two launch files, and the page switches between them
WS = os.path.expanduser('~/ros2-ws')
LAUNCH = {'nav': 'slamurai_launch.py', 'scan': 'scan_launch.py'}
OWN = ('/slamurai_nav/main.py', '/rplidar_ros/', '/slam_toolbox/', '/robot_localization/', '/rf2o_laser_odometry/', '/dwb_controller/', '/lib/nav2_')      # must be gone before the next launch: they hold the motors, the lidar or the position

STEPS = {'scan': ['Stop navigation', 'Start the scan programs', 'Wait for the first map'],                        # shown on the page during a switch
         'nav': ['Stop the scan', 'Start navigation', 'Find the robot on the map'],
         'save': ['Save the map', 'Stop the scan', 'Start navigation', 'Find the robot on the map']}

def processes():
    for d in os.listdir('/proc'):
        if d.isdigit():
            try: a = open('/proc/%s/cmdline' % d).read().split('\0')[:-1]
            except OSError: continue
            if a: yield int(d), a

def launches():
    """running launch files: [(pid, mode, arguments)]"""
    return [(pid, k, a[a.index(f) + 1:]) for pid, a in processes() for k, f in LAUNCH.items() if 'launch' in a and 'slamurai_nav' in a and f in a]

def leftovers(): return [pid for pid, a in processes() if any(o in x for x in a[:2] for o in OWN)]

def signal_all(pids, s):
    for pid in pids:
        try: os.kill(pid, s)
        except OSError: pass

def wait(done, limit):
    t = time.monotonic()
    while time.monotonic() - t < limit:
        if done(): return True
        time.sleep(0.3)
    return done()

def stop_programs():
    """Ctrl+C for the launch file, which then stops its programs (it kills them after 10 s). True when all are gone."""
    signal_all([p for p, _, _ in launches()], signal.SIGINT)
    wait(lambda: not launches(), 20)
    for s in (signal.SIGINT, signal.SIGTERM):                                  # programs that the tuning window restarted are not children of the launch file
        if wait(lambda: not leftovers(), 3): break
        signal_all(leftovers(), s)
    return wait(lambda: not launches() and not leftovers(), 3)

def environment(pid):
    """the settings of the terminal a program was started in"""
    try: return dict(v.split('=', 1) for v in open('/proc/%d/environ' % pid, errors='replace').read().split('\0') if '=' in v)
    except OSError: return {}

def start_programs(mode, args, env=None):
    """starts a launch file that keeps running when the page closes"""
    cmd = 'source /opt/ros/dashing/setup.bash; source %s/install/setup.bash; exec ros2 launch slamurai_nav %s "$@"' % (WS, LAUNCH[mode])
    env = dict(env or os.environ)
    if mode == 'scan': env.pop('DISPLAY', None)                                # no RViz and no second joystick window, the page does both
    with open(os.path.join(WS, 'web_%s.log' % mode), 'w') as log:
        return subprocess.Popen(['bash', '-c', cmd, 'bash'] + args, stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True, env=env)

def loc_status(lines):
    """what global_localize.py is doing, from its log lines: (step 1..5, text, pose it is checking or None)"""
    step, text, cand, slow = 1, 'Finding position', None, False
    for l in lines:
        if '[global_localize +' not in l: continue
        m = re.search(r'ok: x (\S+) y (\S+) yaw (\S+)', l)
        if 'waiting for /map' in l: step, text = 1, 'Waiting for map and lidar'
        elif 'scans ready, searching' in l: step, text = max(step, 2), 'Checking the match' if cand else 'Searching the map'
        elif m: step, text, cand = 3, 'Checking the match', [float(v) for v in m.groups()]
        elif 'not confirmed' in l or 'rejected:' in l: step, text, cand = 2, 'No clear match yet', None
        elif 'no confident pose' in l: slow = True
        elif 'published /initialpose' in l: step, text = 4, 'Setting the position'
        elif 'AMCL pose agrees' in l or 'converged after' in l or 'set by hand' in l: step, text = 5, 'Position found'
    return step, 'Move the robot a little, or set Pose' if slow and step < 4 else text, cand

def save_map(m, name):
    """writes the map and makes it the one navigation starts with (slamurai_launch.py reads map_in_use.txt). Old maps stay."""
    d = os.path.join(WS, 'maps'); os.makedirs(d, exist_ok=True); i, o = m.info, m.info.origin.position
    g = np.array(m.data, dtype=np.int16).reshape(i.height, i.width)[::-1]
    px = np.where(g < 0, 205, np.where(g >= 65, 0, 254)).astype(np.uint8)      # the values of nav2 map_saver
    with open(os.path.join(d, name + '.pgm'), 'wb') as f: f.write(b'P5\n%d %d\n255\n' % (i.width, i.height) + px.tobytes())
    path = os.path.join(d, name + '.yaml')
    with open(path, 'w') as f: f.write('image: %s.pgm\nmode: trinary\nresolution: %.4f\norigin: [%.4f, %.4f, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n' % (name, i.resolution, o.x, o.y))
    use = os.path.join(WS, 'map_in_use.txt')
    with open(use + '.new', 'w') as f: f.write(path + '\n')
    os.replace(use + '.new', use)

# ---- camera (USB 2 has no 424x240 depth and falls back to 640x480 at 15 fps, so ask for 480x270): depth lined up with the colour picture, as the RealSense driver sends it with align_depth
CAM_GAP = 0.1                                  # s between pictures sent to the page; the camera runs at 15 a second
CAM, CAM_FRAME, CAM_GRID = '/camera/', 'camera_color_optical_frame', 6        # one depth value per 6 x 6 pixels: 106 x 80 for 640 x 480

# colour lens from the left depth lens (the driver publishes no transform here): 59 mm to the right, z forward, x right, y down
OPTICAL = np.array([[0, 0, 1, 0], [-1, 0, 0, -.059], [0, -1, 0, 0], [0, 0, 0, 1.]])
# the left depth lens on the robot, m, from the v17 CAD: glass at 0.160, lens 4.6 mm behind it, lenses 47.5 mm from the middle, 164.7 mm above the floor. Used until the robot model has a camera_link
MOUNT = np.array([[1, 0, 0, .1554], [0, 1, 0, .0475], [0, 0, 1, .1647], [0, 0, 0, 1.]])
# the bridge's shell has ROS sourced already, and local_setup takes 0.5 s where setup.bash takes 6 s
# The projector stays at its default power: at full power (360) the USB port tripped on over-current and took the lidar with it. No point cloud: nothing reads it
START = ('source %s/install/local_setup.bash; exec ros2 launch realsense2_camera rs_launch.py align_depth:=true enable_sync:=true enable_pointcloud:=false depth_width:=480 depth_height:=270 depth_fps:=15. '
         'color_width:=640 color_height:=480 color_fps:=15. enable_infra1:=false enable_infra2:=false enable_gyro:=false enable_accel:=false '
         'json_file_path:=%s/install/slamurai_nav/share/slamurai_nav/config/medium_profile.json' % (WS, WS))

def plugged():
    """is a RealSense D455 on the USB bus"""
    for d in glob.glob('/sys/bus/usb/devices/*/idProduct'):
        try:
            if open(d).read().strip() == '0b5c' and open(d[:-9] + 'idVendor').read().strip() == '8086': return True
        except OSError: pass
    return False

def matrix(t):
    """a transform message as a 4 x 4 matrix"""
    p, q = t.translation, t.rotation; x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), p.x], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), p.y],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), p.z], [0, 0, 0, 1.]])

def chain(links, frame, root='base_footprint'):
    """where a frame sits on the robot: links[child] = (parent, matrix). None if a link is missing"""
    m = np.eye(4)
    while frame != root:
        if frame not in links: return None
        frame, k = links[frame]; m = k.dot(m)
    return m

def thin(m):
    """every 4th depth value of every 4th row, mm, 0 = no depth"""
    a = np.frombuffer(bytes(m.data), '<u2').reshape(m.height, m.step // 2)
    return a[CAM_GRID // 2::CAM_GRID, CAM_GRID // 2:m.width:CAM_GRID]

def unraw(b):
    """a sensor_msgs/Image from its wire bytes: Dashing's rclpy takes over 100 ms to turn one picture into a message"""
    def u32(i): return int.from_bytes(b[i:i + 4], 'little')
    def up(i): return (i + 3) // 4 * 4                                          # numbers start at a multiple of 4
    def text(i): return b[i + 4:i + 3 + u32(i)].decode(), i + 4 + u32(i)        # length, letters, a 0
    sec, nanosec = u32(4), u32(8); i = up(text(12)[1])
    height, width = u32(i), u32(i + 4); encoding, i = text(i + 8)
    i = up(i + 1); step, size = u32(i), u32(i + 4)                             # 1 byte of byte order comes before step
    head = SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec))
    return SimpleNamespace(header=head, height=height, width=width, encoding=encoding, step=step, data=memoryview(b)[i + 8:i + 8 + size])

def jpeg(m):
    from PIL import Image as Picture
    f = io.BytesIO(); Picture.frombuffer('RGB', (m.width, m.height), bytes(m.data), 'raw', {'rgb8': 'RGB', 'bgr8': 'BGR'}[m.encoding], m.step, 1).save(f, 'JPEG', quality=80)
    return f.getvalue()

# ---- no-go areas (boxes [x0, y0, x1, y1]) and saved places (name: spots), kept on the robot, one set per map
def map_key():
    try: return open(os.path.join(WS, 'map_in_use.txt')).read().strip()
    except OSError: return 'default'

def load(name):
    try: return json.load(open(os.path.join(WS, name + '.json')))
    except (OSError, ValueError): return {}

def keep(name, value):
    d = load(name); d[map_key()] = value; path = os.path.join(WS, name + '.json')
    with open(path + '.new', 'w') as f: json.dump(d, f)
    os.replace(path + '.new', path)

def inside(p, box, grow=HULL):
    """does the body, with its middle at p, touch the box"""
    return box[0] - grow <= p[0] <= box[2] + grow and box[1] - grow <= p[1] <= box[3] + grow

def stamp(h): return h.stamp.sec + h.stamp.nanosec * 1e-9

class Bridge:
    cam_next = 0.0
    def __init__(self):
        rclpy.init()
        n = self.n = rclpy.create_node('robot_web')
        self.tf, self.goal, self.nav, self.sent_crc = {}, None, 'Idle', {}
        self.drive, self.t_drive, self.zeros, self.offsets = None, 0.0, 0, {}
        self.cmds, self.last_scan, self.last_map = [], 0.0, 0.0
        self.steps, self.step = [], 0
        self.links, self.past, self.cam_until, self.cam_subs, self.K, self.colour = {}, [], 0.0, [], None, None
        self.depth, self.cam_proc, self.cam_look, self.cam_end = None, None, 0.0, 0.0
        self.links['camera_link'] = ('base_footprint', MOUNT)
        self.mode, self.busy, self.note, self.raw, self.planned, self.why, self.leaving = None, '', '', None, False, '', False
        self.gid, self.gone = 0, None
        self.via, self.skipped, self.lag = False, 0, WALL_LAG                  # via: the stops are points of a drawn line, hidden on the page
        self.hits, self.t_hits, self.blocked = np.zeros((0, 2)), 0.0, False      # lidar points in the robot's frame, for slide()
        self.stops, self.left, self.own, self.halt = [], [], [], False         # stops after this goal, goals that Stop left over, own goals not yet echoed, stop asked
        self.start = None                                                    # where the last trip began
        self.recall()
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL)
        # best effort: a reliable /tf stood still for seconds while it waited for one lost message beside the camera pictures
        n.create_subscription(TFMessage, '/tf', self.on_tf, QoSProfile(depth=50, reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT))
        n.create_subscription(TFMessage, '/tf_static', self.on_static, QoSProfile(depth=50, durability=QoSDurabilityPolicy.RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL))
        n.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        n.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        n.create_subscription(Path, '/plan', self.on_plan, 1)
        n.create_subscription(PoseStamped, '/move_base_simple/goal', self.on_goal, 10)
        n.create_subscription(GoalStatusArray, '/NavigateToPose/_action/status', self.on_status, latched)
        self.vel_pub = n.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_pub = n.create_publisher(PoseStamped, '/move_base_simple/goal', 10)
        self.pose_pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cancel = n.create_client(CancelGoal, '/NavigateToPose/_action/cancel_goal')
        n.create_timer(0.05, self.tick)
        n.create_timer(0.1, self.state)
        self.loc = None; n.create_timer(2.0, self.locate)

    def locate(self):
        """tells the page how far the start-up localization is. Its lines are in web_nav.log when the page started navigation"""
        pid = next((p for p, a in processes() if a[0].endswith('python3') and any(x.endswith('global_localize.py') for x in a)), None)
        loc = None
        if pid is not None:
            loc = 1, 'Finding position', None
            try:
                log = os.path.join(WS, 'web_nav.log')
                if os.path.getmtime(log) >= os.stat('/proc/%d' % pid).st_mtime - 1: loc = loc_status(open(log, errors='replace'))      # an older log is from another start
            except OSError: pass
        if loc != self.loc: self.loc = loc; send(k='loc', step=loc and loc[0], text=loc and loc[1], cand=loc and loc[2])

    def recall(self):
        """the no-go boxes and places of the map in use"""
        self.nogo, self.places = load('nogo').get(map_key(), []), load('places').get(map_key(), {})
        send(k='nogo', boxes=self.nogo); send(k='places', places=self.places)

    def pose(self):
        return compose(self.tf['odom'], self.tf['base_footprint']) if len(self.tf) == 2 else None

    def on_tf(self, m):
        for t in m.transforms:
            c = t.child_frame_id.strip('/')
            if c in ('odom', 'base_footprint'):
                p = t.transform.translation; self.tf[c] = (p.x, p.y, yaw(t.transform.rotation))
                if c == 'base_footprint' and len(self.tf) == 2: self.past = self.past[-40:] + [(stamp(t.header), self.pose())]

    def on_static(self, m):
        for t in m.transforms: self.links[t.child_frame_id.strip('/')] = (t.header.frame_id.strip('/'), matrix(t.transform))

    def camera(self):
        """runs the camera, and listens to it, only while a page shows it"""
        now = time.monotonic(); want, p = now < self.cam_until, self.cam_proc
        if p and p.poll() is not None: self.cam_proc = p = None
        if want and not p and now - self.cam_look > 5:
            self.cam_look = now
            if not any('realsense2_camera_node' in x for _, a in processes() for x in a[:1]):      # else it runs already
                if not plugged():
                    if not self.cam_subs: send(k='eye', note='No camera is plugged into the robot')      # said once
                else:
                    send(k='eye', note='Starting the camera')
                    with open(os.path.join(WS, 'web_camera.log'), 'w') as log: self.cam_proc = subprocess.Popen(['bash', '-c', START], stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True)
        if p and not want:
            if not self.cam_end: self.cam_end = now; os.killpg(p.pid, signal.SIGINT)                # Ctrl+C, and if that does not help within 5 s, by force
            elif now - self.cam_end > 5: os.killpg(p.pid, signal.SIGKILL)
        if not p: self.cam_end = 0.0
        if want and not self.cam_subs:
            self.cam_subs = [self.n.create_subscription(CameraInfo, CAM + 'color/camera_info', self.on_info, QoSProfile(depth=2))] + \
                            [self.n.create_subscription(Image, CAM + a, lambda b, f=f: f(unraw(b)), QoSProfile(depth=2), raw=True) for a, f in
                             (('color/image_raw', self.on_colour), ('aligned_depth_to_color/image_raw', self.on_depth))]

    def on_info(self, m): self.K = [m.k[0], m.k[4], m.k[2], m.k[5]]

    def on_colour(self, m): self.colour = m; self.picture()

    def on_depth(self, m): self.depth = m; self.picture()

    def picture(self):
        c, m, T = self.colour, self.depth, chain(self.links, CAM_FRAME)
        if T is None: T = MOUNT @ OPTICAL
        if time.monotonic() > self.cam_until or c is None or m is None or self.K is None or abs(stamp(c.header) - stamp(m.header)) > 0.1 or m.encoding != '16UC1' or (m.width, m.height) != (c.width, c.height): return
        self.colour = self.depth = None                                        # each pair once
        t = stamp(m.header)
        if self.cam_next - 1 < t < self.cam_next - 0.03: return                # 10 of the 15 a second (a clock step back is let through)
        self.cam_next = max(self.cam_next + CAM_GAP, t)
        p = min(self.past, key=lambda q: abs(q[0] - t), default=None)                      # where the robot was when the picture was taken
        z = thin(m)
        send(k='camera', p=p and abs(p[0] - t) < 0.5 and r3(p[1]) or None, T=None if T is None else [round(float(v), 4) for v in T[:3].ravel()], K=[round(float(v), 2) for v in self.K], w=c.width, h=c.height,
             g=CAM_GRID, gw=z.shape[1], gh=z.shape[0], z=base64.b64encode(z.tobytes()).decode(), jpg=base64.b64encode(jpeg(c)).decode())

    def on_map(self, m):
        if self.leaving: return                                               # still a map of the old programs
        self.raw = m
        if self.mode == 'scan' and time.monotonic() - self.last_map < 2: return    # a scan makes a new map each second
        self.last_map = time.monotonic(); self.grid('map', m)

    def tell(self): send(k='mode', mode=self.mode, busy=self.busy, note=self.note, steps=self.steps if self.busy else [], step=self.step)

    def advance(self): self.step += 1; self.tell()

    def ready(self): return self.pose() is not None and (self.mode == 'nav' or self.raw is not None)

    def look(self):
        if not self.busy: self.mode = next((k for _, k, _ in launches()), None); self.tell()

    def begin(self, k):
        if self.busy: return
        if k == 'scan' and 'map_in_use' not in open(os.path.join(WS, 'install/slamurai_nav/share/slamurai_nav/launch/slamurai_launch.py')).read():
            self.note = 'The robot needs its update before it can scan.'; return self.tell()
        if k == 'save' and (self.mode != 'scan' or self.raw is None): self.note = 'There is no new map yet.'; return self.tell()
        self.cancel_goal(); self.drive, self.zeros, self.note = None, 10, ''
        self.busy = {'scan': 'Starting the scan', 'save': 'Saving the map', 'nav': 'Starting navigation'}[k]; self.steps, self.step = STEPS[k], 0; self.tell()
        threading.Thread(target=self.switch, args=(k,)).start()               # not a daemon: a switch finishes even when the page closes

    def switch(self, k):
        self.leaving, raw = True, self.raw
        mode, keep = 'scan' if k == 'scan' else 'nav', os.path.join(WS, 'web_nav_start.json')
        try:
            time.sleep(0.6)                                                   # the robot stands still first
            for pid, m, args in launches():
                if m == 'nav': json.dump([args, environment(pid)], open(keep, 'w'))               # navigation comes back the way it was started
            if k == 'save': save_map(raw, time.strftime('scan_%Y%m%d_%H%M%S')); self.advance()
            if not stop_programs(): self.note = 'Some robot programs did not stop. Close the tuning window and try again.'; return
            self.tf, self.goal, self.nav, self.raw, self.sent_crc, self.leaving, self.mode = {}, None, 'Idle', None, {}, False, mode; send(k='plan', pts=[])
            self.stops, self.left, self.own, self.halt = [], [], [], False
            self.start = None; self.recall()
            args, env = json.load(open(keep)) if os.path.exists(keep) else (['safety:=false'], None)
            if mode == 'scan': args = []
            self.busy = 'Starting the scan' if mode == 'scan' else 'Starting navigation'; self.advance()
            p = start_programs(mode, args, env)                               # the launch file needs about 25 s before its first program runs
            wait(lambda: p.poll() is not None or leftovers(), 60); self.advance()
            wait(lambda: p.poll() is not None or self.ready(), 60)            # normally 5 s for a scan, 12 s for navigation
            if p.poll() is not None: self.note = 'It did not start. See ~/ros2-ws/web_%s.log on the robot.' % mode
            elif not self.ready(): self.note = 'The scan runs, but no map has come yet. Is the lidar turning?' if mode == 'scan' else 'Navigation runs, but the robot has not found itself on the map. Use Pose to show it where it is.'
        except Exception as e: self.note = 'Problem: %s' % e
        finally: self.busy, self.leaving = '', False; self.look()

    def grid(self, kind, m, base=(0., 0., 0.)):
        raw = np.array(m.data, dtype=np.int8).tobytes(); i, o = m.info, m.info.origin
        crc = zlib.crc32(raw)
        if kind == 'map' and self.sent_crc.get(kind) == crc: return          # the map server repeats the same map
        self.sent_crc[kind] = crc
        send(k=kind, w=i.width, h=i.height, res=round(i.resolution, 4), o=r3(compose(base, (o.position.x, o.position.y, yaw(o.orientation)))), data=base64.b64encode(raw).decode())

    def on_scan(self, m):
        r = np.array(m.ranges, dtype=float); a = m.angle_min + m.angle_increment * np.arange(len(r))
        r[~np.isfinite(r)] = 0; ok = (r > m.range_min) & (r < min(m.range_max, 8.0)); step = max(1, int(ok.sum()) // 500)
        q = np.stack([r * np.cos(a), r * np.sin(a)], 1)[ok]                    # the lidar sits on the robot centre, yaw 0
        now = time.monotonic()
        if now - self.t_hits < 0.5: self.lag = max(WALL_LAG, now - self.t_hits + 0.1)      # s: brake earlier if the scans come slower
        self.hits, self.t_hits = q[np.hypot(q[:, 0], q[:, 1]) < HULL + 0.4], time.monotonic()      # all near points, at every scan
        p = self.pose()
        if p is None or time.monotonic() - self.last_scan < 0.10: return           # every scan of the lidar (one per 0.14 s), the page glides between them
        self.last_scan = time.monotonic(); q = q[::step]
        send(k='scan', p=r3(p), pts=(q * 100).round().astype(int).ravel().tolist())

    def guard(self, pts):
        """Nav2 does not know the no-go areas, so a way through one is cancelled. A box the robot is in already does not count, so it can leave"""
        here = self.pose(); boxes = [b for b in self.nogo if here is None or not inside(here, b)]
        if self.goal and not self.halt and any(inside(p, b) for p in pts for b in boxes):
            self.cancel_goal(); send(k='alert', note='Stopped: the way goes through a no-go area.')

    def on_plan(self, m):
        self.planned = True
        if self.nogo: self.guard([(p.pose.position.x, p.pose.position.y) for p in m.poses])
        send(k='plan', pts=[round(v, 2) for p in m.poses[::3] + m.poses[-1:] for v in (p.pose.position.x, p.pose.position.y)])

    def go(self, x, y, a):
        self.goal_pub.publish(self.stamped(PoseStamped(), x, y, a)); self.own.append((x, y)); self.new_goal((x, y, a))

    def on_goal(self, m):
        g = (m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
        if g[:2] in self.own: self.own.remove(g[:2]); return                  # the echo of go()
        self.stops, self.via = [], False; self.new_goal(g)                                     # a goal from RViz replaces the list

    def new_goal(self, g):
        self.goal, self.planned, self.why, self.gone, self.left, self.halt = g, False, '', self.gid, [], False
        if self.nav != 'Driving': self.nav = 'Idle'                           # the result of the goal before no longer counts

    def on_status(self, m):
        if m.status_list:
            s = max(m.status_list, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec))
            gid = s.goal_info.stamp.sec * 1000 + s.goal_info.stamp.nanosec // 1000000
            if gid == self.gone: return                                       # still about the goal that was replaced
            self.gid, self.nav = gid, NAV.get(s.status, 'Idle')
            if s.status == 6 and self.goal: self.why = 'It got stuck on the way.' if self.planned else 'There is no path to that spot.'
            if self.halt and self.nav == 'Driving': self.cancel_goal()        # Stop came before Nav2 had taken this goal
            if s.status > 3:
                was, rest, self.goal, self.stops, self.halt = self.goal, self.stops, None, [], False
                self.skipped = 0 if s.status == 4 else self.skipped + 1
                on = rest and (s.status == 4 or s.status == 6 and self.via and self.skipped <= 3)     # arrived, or one point of a drawn line has no way to it: on to the next
                if not (on and self.via): send(k='plan', pts=[])                 # between the hidden points of a drawn line the path stays on the page
                if on:
                    self.nav = 'Driving'; self.stops = rest[1:]; self.go(*rest[0])
                elif s.status > 4 and was: self.left = [was] + rest           # stopped or failed: kept for Continue

    def state(self):
        p = self.pose()
        if self.via and p and self.goal and self.stops and not self.halt and self.nav == 'Driving' and math.hypot(self.goal[0] - p[0], self.goal[1] - p[1]) < NEXT:
            rest = self.stops[1:]; self.go(*self.stops[0]); self.stops = rest
        send(k='state', t=round(time.monotonic(), 3), pose=p and r3(p), route=[r3(q) for q in self.stops] if self.via else [], goal=self.goal and r3(self.goal), nav='Manual' if self.drive else self.nav, back=self.start and r3(self.start), blocked=self.blocked, why=self.why, gid=self.gid, stops=[] if self.via else [r3(q) for q in self.stops], left=[r3(q) for q in self.left])

    def cancel_goal(self):
        self.halt = bool(self.goal)
        if self.nav == 'Driving' and self.cancel.service_is_ready(): self.cancel.call_async(CancelGoal.Request())

    def stamped(self, m, x, y, a):
        m.header.frame_id = 'map'; m.header.stamp = self.n.get_clock().now().to_msg()
        q = m.pose.pose if hasattr(m.pose, 'pose') else m.pose
        q.position.x, q.position.y, q.orientation.z, q.orientation.w = x, y, math.sin(a / 2), math.cos(a / 2)
        return m

    def command(self, c, now):
        k = c.get('k')
        if self.busy and k not in ('beat', 'stop'): return
        if k == 'beat':
            fresh(self.offsets, c['id'], c['t'], now)
            if c.get('cam'): self.cam_until = now + 2.5                       # pages beat once per second
        elif k == 'drive':
            v = clamp_drive(c['x'], c['y'], c['w'])
            if v is None or not fresh(self.offsets, c['id'], c['t'], now): return
            if v == (0., 0., 0.): self.release()
            else:
                if self.drive is None: self.cancel_goal()                     # the joystick takes over from Nav2
                self.drive, self.t_drive = v, now
        elif k in ('scan', 'save', 'nav'): self.begin(k)
        elif k == 'back':
            was, here = self.start, self.pose()
            if was and here: self.stops, self.start, self.via = [], here, False; self.go(*was)   # pressed again: return to here
        elif k == 'nogo':
            if 'box' in c:
                x0, y0, x1, y1 = [float(v) for v in c['box']]
                if not all(math.isfinite(v) for v in (x0, y0, x1, y1)) or len(self.nogo) >= 20: return
                self.nogo = self.nogo + [[round(min(x0, x1), 2), round(min(y0, y1), 2), round(max(x0, x1), 2), round(max(y0, y1), 2)]]
            else: x, y = [float(v) for v in c['at']]; self.nogo = [b for b in self.nogo if not inside((x, y), b, 0.0)]
            keep('nogo', self.nogo); send(k='nogo', boxes=self.nogo)
        elif k in ('mark', 'forget'):
            name = str(c['name']).strip()[:24]
            if k == 'mark':                                                   # the trip under way (goal and stops), else where the robot is
                here = self.pose(); spots = [self.goal] + self.stops if self.goal else [here] if here else []
                if 'x' in c:                                                  # a spot tapped on the page
                    p = (float(c['x']), float(c['y']), float(c['a'])); spots = [p] if all(math.isfinite(v) for v in p) else []
                if not name or not spots or (name not in self.places and len(self.places) >= 12): return
                self.places[name] = [r3(p) for p in spots]
            else: self.places.pop(name, None)
            keep('places', self.places); send(k='places', places=self.places)
        elif k == 'run':
            spots = self.places.get(str(c['name']))
            if spots:
                if not self.goal: self.start = self.pose()
                self.stops, self.via = [tuple(p) for p in spots[1:]], False; self.go(*spots[0])
        elif k == 'route':
            here, pts = self.pose(), [(float(x), float(y)) for x, y in c['pts']]
            if here is None or not 2 <= len(pts) <= 120 or not all(math.isfinite(v) for q in pts for v in q): return
            if not self.goal: self.start = here
            spots = [(x, y, here[2]) for x, y in pts]                          # the robot drives sideways as needed, it keeps its heading
            self.stops, self.via = spots[1:], True; self.go(*spots[0])
        elif k == 'stop': self.cancel_goal(); self.drive, self.zeros = None, 10
        elif k == 'drop': self.stops = [q for q in self.stops if math.hypot(q[0] - float(c['x']), q[1] - float(c['y'])) > 0.01]      # sent back as shown, rounded to mm
        elif k == 'resume':
            q = self.left[1 if c.get('skip') else 0:]
            if q: self.stops = q[1:]; self.go(*q[0])
        elif k in ('goal', 'add', 'pose'):
            x, y, a = float(c['x']), float(c['y']), float(c['a'])
            if not all(math.isfinite(v) for v in (x, y, a)): return
            if k == 'add' and self.goal and not self.halt:
                if len(self.stops) < 9: self.stops.append((x, y, a))          # 9 = one digit on the marker
            elif k != 'pose':
                if not self.goal: self.start = self.pose()                    # a new trip: Go back returns here
                self.stops, self.via = [], False; self.go(x, y, a)
            else:
                m = self.stamped(PoseWithCovarianceStamped(), x, y, a)
                m.pose.covariance[0] = m.pose.covariance[7] = 0.25; m.pose.covariance[35] = 0.0685   # the values RViz sends
                self.pose_pub.publish(m)

    def release(self):
        if self.drive: self.drive, self.zeros = None, 10                      # 0.5 s of zeros, then silent: Nav2 needs /cmd_vel

    def tick(self):
        now = time.monotonic()
        while self.cmds:
            t, c = self.cmds.pop(0)
            try: self.command(c, t)
            except (KeyError, TypeError, ValueError): pass                    # a broken message does nothing
        if self.drive and now - self.t_drive > HOLD: self.release()
        m = Twist()
        self.blocked = False
        if self.drive:
            x, y, w = self.drive
            c, s = math.cos(w * (now - self.t_hits)), math.sin(w * (now - self.t_hits))      # the robot has turned since the scan: turn the points back
            m.linear.x, m.linear.y = slide(x, y, self.hits.dot(np.array([[c, -s], [s, c]])), now - self.t_hits, self.lag); m.angular.z = w
            self.blocked = math.hypot(x - m.linear.x, y - m.linear.y) > 0.02
        elif self.zeros > 0: self.zeros -= 1
        else: return
        self.vel_pub.publish(m)

def health():
    def cpu():
        v = [int(x) for x in open('/proc/stat').readline().split()[1:9]]; return sum(v), v[3] + v[4]
    a = cpu(); i = 0; vin = None
    while True:
        if i % 5 == 0:
            try: vin = int(subprocess.check_output(['sudo', '-n', '/usr/local/bin/read-vin'])) / 1000.0
            except Exception: vin = None
        i += 1; time.sleep(2); b = cpu()
        send(k='health', cpu=round(100 * (1 - (b[1] - a[1]) / max(b[0] - a[0], 1))), vin=vin); a = b

def main():
    b = Bridge()
    threading.Thread(target=health, daemon=True).start()
    def watch():
        while True: b.look(); time.sleep(2)
    threading.Thread(target=watch, daemon=True).start()
    def read():
        for line in sys.stdin:
            try: b.cmds.append((time.monotonic(), json.loads(line)))
            except ValueError: pass
        b.closed = True
    b.closed = False
    threading.Thread(target=read, daemon=True).start()
    try:
        while rclpy.ok() and not b.closed: b.camera(); rclpy.spin_once(b.n, timeout_sec=0.05)
    finally:
        if b.drive:
            for _ in range(3): b.vel_pub.publish(Twist()); time.sleep(0.05)  # ssh closed while driving: stop
        if b.cam_proc:
            b.cam_until = 0.0
            while b.cam_proc: b.camera(); time.sleep(0.1)

if __name__ == '__main__': main()
