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
| `jog` | When a D-pad or Z button is released | `x_mm`, `y_mm`, `z_mm`, `joints` |
| `home` | HOME button | `joints` |
| `stop` | STOP button (emergency stop) | none |
| `detect`, `detections` | AI button | `results` [{label, conf, bbox_px, pos_mm}] |
| `calibration` | CALIB → APPLY | `points`, `matrix` |
| `delivered`, `reset` | Figure dropped in GOAL / RESET | `slot`, `color`, `shape` |

The robot can send these JSON frames back:

| op | Effect in the app |
|---|---|
| `ack` (`id`) | Confirms that the command arrived. Not shown in the log. |
| `error` (`id`, `message`) | Shown in red. The status line shows the message. |
| `estop` | Robot-side emergency stop. The app stops like the STOP button. |
| Anything else (e.g. `state`) | Shown in the log in blue. |
