# State

- Checks: `python tests/test_bridge.py`. Page: open `/?replay`, run `replay/check.js` in the console, then `await T2()`; `errs` must be empty.
- The files in `web/js/` are plain scripts that share one scope. Load order in `index.html` matters.
- Page: "Robot 4 simple" (user's pick): 3D view behind the robot, flat map below, joystick and turn bar. Path is a see-through green bar.
- Decisions: dark room, no login, no saved places, no person detection (user's picks). Not wanted: grey scene when offline, new object colour.
- The server sends the page with `no-store`, so a phone never mixes old and new files.
- Limits: joystick 0.3 m/s and 0.5 rad/s, a command older than 0.3 s counts as released. The bridge ends 30 s after the last page closes.
- The camera mount place is `MOUNT` in `bridge.py`, from the v17 CAD.
- Not tested on the real robot: driving from the page, stops, the JS file split.
- Older versions and the design history stay outside this repo (`robot_web/backup`, `slip_fusion/STATE.md`).
