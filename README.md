# SLAMurai viewer

A web page that replaces RViz for the SLAMurai robot. It runs on a PC and works from a PC or phone on the same Wi-Fi.

![Driving in a demo room](docs/demo.gif)

- 3D view that follows the robot, and a flat map of the house
- Tap to send a goal, hold to add stops, set the pose
- Joystick and keys (W A S D, Q E), and a Stop button
- Depth camera view, and a new map scan from the page

## Run

    pip install -r requirements.txt
    python server.py

Open the printed address. The server logs in to the robot with `ssh` (key login, host set in `server.py`) and runs `bridge.py` there, so the robot opens no new port. The page has no login: use it on your home network only.

## Try it without the robot

    cd replay
    python make_demo.py
    python make_scan.py
    cd ..
    python server.py

Open `http://localhost:8090/?replay`.

## Layout

| Path | What it is |
|---|---|
| `server.py` | web server on the PC |
| `bridge.py` | ROS 2 (Dashing) side, sent to the robot over ssh |
| `web/` | the page: `index.html`, `style.css`, `js/` |
| `replay/` | demo data, recordings, single-file page, video clips |
| `tests/` | `python tests/test_bridge.py` on the PC, `test_switch.py` on the robot |
| `robot_update/` | one-time change to the robot's launch file |

Real recordings contain the map of your home. Git ignores them: do not add them. This repo is public.

## Port it to another Nav2 robot

The page only needs the standard Nav2 topics. The robot-specific parts are in a few places. This port is not tested on another robot.

1. **Login:** set `HOST` in `server.py` to your robot. Set up ssh key login.
2. **ROS version:** this code is for ROS 2 Dashing. On a newer release:
   - `server.py`, `bridge.py`: change `/opt/ros/dashing`.
   - `bridge.py`: `/move_base_simple/goal` becomes `/goal_pose`, and `/NavigateToPose/_action/...` becomes `/navigate_to_pose/_action/...`.
   - If `QoSDurabilityPolicy.RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL` fails, use `QoSDurabilityPolicy.TRANSIENT_LOCAL`.
3. **Frames and topics** (`bridge.py`): it expects TF `map` → `odom` → `base_footprint`, and `/map`, `/scan`, `/plan`, `/initialpose`, `/cmd_vel`. It assumes the lidar is at the robot's center, facing forward. If yours is not, change `on_scan`.
4. **Speed:** `V_MAX`, `W_MAX` in `bridge.py`, and `VMAX`, `WMAX` in `web/js/core.js`. A differential drive robot cannot move sideways, so it ignores that part of the joystick.
5. **Size and shape:** `HULL` (body radius, m) in `web/js/motion.js`, and the robot model in `web/js/scene.js`.

Optional parts. They do nothing useful until you change them:

- **New scan / save map:** set `WS`, `LAUNCH` and `OWN` in `bridge.py`, and the `slamurai_nav` package name in `launches()` and `start_programs()`. Your navigation launch file must load the map named in `map_in_use.txt` (see `robot_update/apply.py`).
- **Camera:** `CAM`, `START` and `MOUNT` in `bridge.py` (RealSense D455).
- **Battery:** `health()` calls `read-vin`, and `server.py` assumes a 3S LiPo.

Start with the drive wheels off the ground, and check Stop first.
