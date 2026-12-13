# 2000万パワーズ (20 Million Powers)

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
- **Mock robot bridge:** every command is logged as JSON (`pick`, `movej`, `movel`, `gripper`, `jog`, `home`, `stop`, `detect`, `detections`, `calibration`). Replace `bridge.send()` to drive a real robot over WebSocket or HTTP.

## Keyboard
- Arrow keys: jog X/Y.
- Q / E: Z up / Z down.
- A: AI. G: grab. O: release. H: home.
- S or Esc: stop.
- Enter: catch the selected figure. R: reset.
