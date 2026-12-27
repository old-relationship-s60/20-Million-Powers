# 20 Million Powers

An 8-bit, NES-style pixel-art control screen for a 6-axis robot arm. It is a single file with no dependencies: open `index.html` in a browser.

## Features
- **Crane-game style picking:** tap one of nine original superhuman wrestler figures (red/blue/green × cube/oval/pyramid heads). The arm grabs it and drops it in the GOAL chute.
- **Retro controller with these buttons:**
  - D-pad jogs the arm in X/Y; ▲/▼ move the Z axis.
  - **AI** detects the figures. **GRAB** picks the detected target.
  - **RELEASE**, **HOME** and **STOP** (emergency stop).
  - **CALIB**, **RESET**, **BGM** and **SOUND**.
- **Calibration:** 3-point screen-to-arm XY calibration (affine transform), saved in localStorage.
- **Live chart:** joint angles J1–J6 over the last 6 seconds.
- **Robot WebSocket bridge:** connect to a real robot from the panel under the controller. When not connected, commands are only logged (mock mode).

## Keyboard
- Arrow keys: jog X/Y.
- Q / E: Z up / Z down.
- A: AI. G: grab. O: release. H: home.
- S or Esc: stop.
- Enter: catch the selected figure. R: reset.

## Connecting a robot (WebSocket)
1. Start a WebSocket server on the robot side. To try it without hardware, run the mock server:
   ```
   pip install websockets
   python tools/mock_robot_server.py --port 8765
   ```
2. In the app, type the address (default `ws://localhost:8765`) and press **CONNECT**. The lamp turns green (ONLINE).
3. To connect on page load, add the address to the URL: `index.html?ws=ws://localhost:8765`.

The address is saved in localStorage. If the connection drops, the app retries after 1, 2, 4, 8 and then every 10 seconds until you press **DISCONNECT**.

### Browser security
- The GitHub Pages site is served over `https://`. From an HTTPS page, browsers block plain `ws://` connections except to `localhost` / `127.0.0.1`.
- To reach a robot at a LAN address such as `ws://192.168.1.20:8765`, use either:
  - `wss://` (TLS) on the robot side, or
  - open `index.html` from a local file or over plain `http://`.

### Protocol
Each command is one JSON text frame:

```json
{"id": 12, "ts": 1765600000000, "op": "movej", "to": "approach", "joints": [18.3, -60.0, 158.0, 0.0, 82.0, 0.0]}
```

| op | When it is sent | Main fields |
|---|---|---|
| `hello` | After connecting | `app`, `protocol` (1), `joints` |
| `pick` | Start of an automatic pick | `slot`, `row`, `col`, `color`, `shape`, `pos_mm` {x,y,z} |
| `movej` | Joint move (approach / goal / home) | `to`, `joints` [J1..J6] in degrees |
| `movel` | Straight-line move (grasp / retreat) | `to`, `joints` |
| `gripper` | GRAB / RELEASE / during picks | `state`: `open` or `close` |
| `jog_start` | D-pad / Z button pressed | `dx`, `dy`, `dz` (-1, 0 or 1) |
| `jog_stop` | D-pad / Z button released | none |
| `jog` | When a D-pad or Z button is released (GUI position summary) | `x_mm`, `y_mm`, `z_mm`, `joints` |
| `home` | HOME button | `joints` |
| `stop` | STOP button (emergency stop) | none |
| `detect`, `detections` | AI button | `results` [{class_id, label, conf, color, scr, pos_mm}] (offline mock: {label, conf, bbox_px, pos_mm}) |
| `calibration` | CALIB → APPLY (offline, on-screen calibration) | `points`, `matrix` |
| `adjust_xy` | CALIB while connected (robot hand-eye calibration) | none |
| `delivered`, `reset` | Figure dropped in GOAL / RESET | `slot`, `color`, `shape` |

The robot can send these JSON frames back:

| op | Effect in the app |
|---|---|
| `ack` (`id`) | Confirms that the command arrived. Not shown in the log. |
| `error` (`id`, `message`) | Shown in red. The status line shows the message. |
| `estop` | Robot-side emergency stop. The app stops like the STOP button. |
| `state` (`joints`, `pose`, `moving`, `task`, `hand`) | Shown on the line above the log (real robot joints and TCP position). |
| `frame` (`jpeg` base64, `w`, `h`) | Shown in the CAMERA panel. |
| Anything else (e.g. `detections`, `done`) | Shown in the log in blue. |

## Using it as the GUI for uroarm
[`tools/uroarm_server.py`](tools/uroarm_server.py) replaces the PySimpleGUI window of [uroarm](https://github.com/teatime77/uroarm)'s `arm.py`. It reuses `arm.py`'s motion code, so the servo settings, kinematics and hand-eye calibration in `data/arm.json` work as before.

1. Copy `tools/uroarm_server.py` into the uroarm folder, next to `arm.py`.
2. `pip install websockets`
3. Run `python uroarm_server.py`. The camera image appears in the GUI's **CAMERA** panel (about 10 frames per second), with the TCP marker as a red dot and the AI target as a blue dot.
   - `--window`: also open `arm.py`'s OpenCV camera window.
   - `--no-camera`: run without the camera and AI.
   - `--port`: change the port.
4. Open this GUI and press **CONNECT** (`ws://localhost:8765`).

| GUI | uroarm (`arm.py`) |
|---|---|
| HOME | Ready: `move_to_ready()` |
| GRAB / RELEASE (no AI target) | `close_hand()` / `open_hand()` |
| D-pad / ▲▼ (hold) | Moves the TCP continuously in x / y / z (40 mm/s) using `inverse_kinematics()` |
| CALIB (while connected) | Reset + Adjust XY: hand-eye calibration with `calibrate_xy()`. The result is saved to `data/arm.json`. |
| AI | AI: starts YOLO (`infer.Inference`) if needed and waits for a detection (class id, class name, confidence, position, block colour). The GUI shows the matching figure for a moment, then catches it and sends `pick`, so the robot runs `arm.grab()` on the real block. The figure is chosen by the class name (colour words red/green/blue, shape words pyramid/oval/cube) or else by the block colour |
| GRAB after AI | Grab: `grab()` with the latest detection |
| STOP | Stops the current motion at once |

### Notes
- **Camera does not open:** the server prints `WARNING: camera N did not open`. Check `camera-index` in `data/arm.json`, and close `arm.py` or any other app that uses the camera. If the camera fails while the server runs, the CAMERA panel and the status line show `CAMERA ERROR`.
- **YOLO class names:** the server reads them from the model in `infer.MODEL_PATH` (needs `ultralytics`). To set them yourself, add `"class-names": {"0": "green_cube", ...}` to `data/arm.json`.
- **CAMERA panel says why there is no image:** `NO CAMERA STREAM` means the robot PC runs an older `uroarm_server.py` (copy the new one into the uroarm folder again). `CAMERA OFF` means the server was started with `--no-camera`. The server prints `camera: sending WxH images to the GUI` once images are going out; a marker or AI error is printed but does not stop the image.
- **Hand-eye calibration (CALIB):**
  - While the GUI is connected, CALIB asks for confirmation, then runs Adjust XY on the robot.
  - The arm moves over 4 points twice. At each point it lowers itself until the ArUco markers measure the TCP at `PLACE_Z`.
  - The status line shows `height ... mm` while it runs. When it finishes, AI and GRAB use the new calibration.
  - Without a connection, CALIB opens the GUI's own on-screen 3-point calibration instead.
- **Jog direction:** if a D-pad direction moves the wrong way, flip the sign in `JOG_MAP` at the top of the server.
- **During a grab:**
  - The real path comes from `arm.grab()`.
  - The GUI animation and its `movej` / `movel` / `gripper` commands are only logged by the server, not executed.
  - While a motion is running, other motion commands return a `busy` error. Press STOP first.
- **Status line:** the server sends `state` 5 times a second. The GUI shows the real joint angles and TCP position on the line above the log.
