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
