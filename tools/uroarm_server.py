#!/usr/bin/env python3
"""WebSocket server that lets the 2000万パワーズ web GUI drive a uroarm robot arm.

It takes the place of the PySimpleGUI window in uroarm's arm.py
(https://github.com/teatime77/uroarm). The motion code of arm.py is reused as is
(move_to_ready, open_hand / close_hand, grab, move_xyz, ...), so the servo
settings, kinematics and hand-eye calibration in data/arm.json behave the same.

Setup
  1. Copy this file into the uroarm folder (next to arm.py, servo.py, kinematics.py).
  2. pip install websockets
  3. python uroarm_server.py              (the camera image is shown in the web GUI;
                                          --window: also open arm.py's "camera" window,
                                          --no-camera: no camera / AI)
  4. Open the web GUI and press CONNECT (ws://localhost:8765), or open it with
     ?ws=ws://<robot-pc>:8765

Commands from the GUI (JSON, one per frame) and what this server does with them
  hello                 reply with the current state
  home                  arm.py "Ready": move_to_ready()
  stop                  stop the current motion at once (servos hold where they are)
  gripper open/close    open_hand() / close_hand()
  jog_start dx,dy,dz    move the TCP continuously (-1/0/1 per axis) until jog_stop
  jog_stop              end the jog
  adjust_xy             arm.py "Reset" + "Adjust XY": hand-eye calibration (CALIB button)
  detect                arm.py "AI": start YOLO (infer.Inference) if needed, wait for a detection,
                        reply with detections; the GUI then sends pick
  pick                  arm.py "Grab": grab() using the latest AI detection
  movej / movel / jog / detections / calibration / delivered / reset
                        GUI-side animation and bookkeeping: logged, not executed

Messages to the GUI
  ack {id}                       every command that arrived
  error {id, message}            a command could not be done
  state {joints, pose, moving, task, hand[, tcp_height]}   5 times a second
  detections {results:[{class_id, label, conf, color, scr, pos_mm}]}   answer to detect
                                 (label: YOLO class name, from the model or "class-names" in data/arm.json;
                                  color: block colour seen by the camera at the detected point)
  frame {jpeg, w, h}             camera image (base64 JPEG, about 10 per second)
  done {task}                    a motion task finished (ready, grab, hand, adjust_xy, ...)
"""
import argparse
import base64
import asyncio
import json
import math
import threading
import time

import numpy as np
import websockets


def dumps(msg):
    # numpy scalars (float32 from the kinematics) are not JSON serializable by default
    return json.dumps(msg, default=float)

import arm  # uroarm's arm.py; importing it does not open its window
from util import nax, read_params, write_params, degree
from servo import init_servo, servo_angles, servo_to_angle
from kinematics import forward_kinematics, inverse_kinematics

JOG_SPEED = 40.0   # mm/s of the TCP while a D-pad / Z button is held
TICK = 0.005       # seconds between motion steps (arm.py polls its window with timeout=1 ms)
STATE_EVERY = 0.2  # seconds between state messages
FRAME_W = 480      # width of the camera image sent to the GUI

# GUI D-pad / Z direction -> uroarm TCP axes (x: reach forward, y: sideways, z: up).
# Flip a sign here if a button moves the arm the wrong way on your setup.
JOG_MAP = {
    "dx": ("y", -1.0),   # D-pad right -> -y
    "dy": ("x", -1.0),   # D-pad up (dy=-1) -> +x (away from the base)
    "dz": ("z", -1.0),   # Z down (dz=+1) -> -z
}


DETECT_FRESH = 0.5   # seconds: a detection made this recently while idle is used at once
DETECT_TIMEOUT = 25  # seconds to wait for a detection (the first YOLO start takes a while)
NAN4 = (-1, 0.0, float("nan"), float("nan"))


def infer_result(r):
    """Inference.get() -> (class_id, confidence, cx, cy).
    The YOLO infer.py returns (class_id, confidence, cx, cy) and (-1, 0.0, nan, nan) when it has
    no new result; the older infer.py returns (cx, cy)."""
    if r is None:
        return NAN4
    r = tuple(r)
    if len(r) == 4:
        c, conf, x, y = r
    elif len(r) == 2:
        c, conf, (x, y) = -1, 0.0, r
    else:
        raise ValueError(f"Inference.get() returned {len(r)} values")
    return int(c), float(conf), float(x), float(y)


# OpenCV hue (0-179) ranges of the block colours; the GUI picks a figure of the same colour
HUES = [("red", 0, 8), ("orange", 8, 20), ("yellow", 20, 35), ("green", 35, 85),
        ("blue", 85, 130), ("purple", 130, 160), ("red", 160, 180)]


def block_color(img, x, y, r=14):
    """Colour name of the block around screen point (x, y): the most common hue of the
    saturated pixels in a small square, or white / black / unknown."""
    import cv2
    if img is None or math.isnan(x) or math.isnan(y):
        return "unknown", None
    h, w = img.shape[:2]
    x0, x1 = max(0, int(x) - r), min(w, int(x) + r + 1)
    y0, y1 = max(0, int(y) - r), min(h, int(y) + r + 1)
    if x0 >= x1 or y0 >= y1:
        return "unknown", None
    hsv = cv2.cvtColor(np.ascontiguousarray(img[y0:y1, x0:x1]), cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(int)
    med = [int(v) for v in np.median(hsv, axis=0)]
    vivid = hsv[(hsv[:, 1] >= 70) & (hsv[:, 2] >= 50)]
    if len(vivid) < len(hsv) * 0.25:   # mostly grey: white / black block
        return ("white" if med[2] >= 150 else "black" if med[2] < 60 else "unknown"), med
    votes = {}
    for name, lo, hi in HUES:
        votes[name] = votes.get(name, 0) + int(((vivid[:, 0] >= lo) & (vivid[:, 0] < hi)).sum())
    return max(votes, key=votes.get), med


class Robot:
    def __init__(self, use_camera, show_window=False):
        self.params = read_params()
        arm.params = self.params          # arm.py functions read these module globals
        arm.is_moving = False
        arm.frame = None
        arm.inference = None
        init_servo(self.params)
        self.use_camera = use_camera
        if use_camera:
            from camera import initCamera
            from marker import init_markers
            init_markers(self.params)
            initCamera(self.params)
            import camera
            cap = getattr(camera, "cap", None)
            if cap is None or not cap.isOpened():
                print(f"WARNING: camera {self.params.get('camera-index')} did not open. Check 'camera-index' in "
                      "data/arm.json and close arm.py or other apps using the camera.")
        self.show_window = use_camera and show_window
        self.camera_error = None
        self.vision_error = None
        self.raw = None
        self.det = NAN4                   # latest AI detection (class_id, confidence, cx, cy)
        self.det_time = 0.0
        self.last_poll = 0.0
        self.outbox = []                  # messages a motion task wants sent to the GUI
        self.class_names = {int(k): v for k, v in self.params.get("class-names", {}).items()} \
            if isinstance(self.params.get("class-names"), dict) else {}
        self.streamed = False
        # marker state used by arm.calibrate_xy() / get_tcp() (module globals in arm.py)
        arm.marker_ids = self.params["marker-ids"]
        arm.marker_table = np.array([[0] * 5] * len(arm.marker_ids), dtype=np.float32)
        arm.plane_points = []
        arm.normal_vector = None
        arm.basis_point = None
        arm.tcp_cam, arm.tcp_scr, arm.tcp_height = None, None, np.nan
        self.moving = None                # current motion generator (like arm.py's `moving`)
        self.task = None
        self.hand = None
        self.work = None                  # last AI detection: (scr_x, scr_y, arm_x, arm_y, arm_z)
        self.last_frame = 0.0
        self.jpeg = None                  # latest camera image for the GUI, sent by run()
        self.sending = None               # frame broadcast in progress (skip frames for slow clients)
        self.clients = set()

    # ---- motion loop: same idea as arm.py's while-loop, one generator step per tick ----
    def start(self, task, gen):
        self.moving, self.task = gen, task

    def stop(self):
        self.moving, self.task = None, None
        arm.is_moving = False

    async def run(self):
        last_state = 0.0
        while True:
            if self.moving is not None:
                try:
                    next(self.moving)
                    await self.flush()
                except StopIteration:
                    await self.flush()
                    task = self.task
                    self.moving, self.task = None, None
                    self.params["prev-servo"] = [float(v) for v in servo_angles]   # plain floats: numpy 2 keeps float32
                    write_params(self.params)
                    await self.broadcast({"op": "done", "task": task})
                except Exception as e:  # keep serving if one motion fails
                    task = self.task
                    self.stop()
                    await self.broadcast({"op": "error", "message": f"{task}: {e}"})
            if self.use_camera:
                try:
                    self.camera_tick()
                except Exception as e:   # never let the camera stop the robot
                    self.set_camera_error(f"{type(e).__name__}: {e}")
                if self.jpeg is not None and (self.sending is None or self.sending.done()):
                    self.sending = asyncio.ensure_future(self.broadcast(self.jpeg))
                self.jpeg = None
            now = time.time()
            if now - last_state >= STATE_EVERY:
                last_state = now
                try:
                    await self.broadcast(self.state())
                except Exception as e:  # a bad state message must not stop the motion loop
                    print("state error:", e)
            await asyncio.sleep(TICK)

    def camera_tick(self):
        # The camera part of arm.py's main loop, every 0.1 s: AI inference while idle,
        # ArUco markers / TCP height while the arm is still, and the "camera" window.
        if time.time() - self.last_frame < 0.1:
            return
        self.last_frame = time.time()
        import cv2
        from camera import getCameraFrame
        try:
            frame = getCameraFrame()
        except Exception as e:           # camera unplugged / busy: report, keep serving
            self.set_camera_error(f"could not read the camera ({type(e).__name__}: {e})")
            return
        if frame is None or getattr(frame, "size", 0) == 0:
            self.set_camera_error("the camera returned no image")
            return
        self.camera_error = None
        self.raw = frame.copy()           # undrawn image, for the block colour
        try:
            self.vision(frame)
        except Exception as e:           # markers / AI failed: still show the image
            msg = f"{type(e).__name__}: {e}"
            if msg != self.vision_error:
                self.vision_error = msg
                print("marker / AI error (the image is still sent):", msg)
        arm.frame = frame
        if self.clients:                  # camera image for the web GUI
            try:
                h, w = frame.shape[:2]
                small = frame if w <= FRAME_W else cv2.resize(frame, (FRAME_W, round(h * FRAME_W / w)))
                ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if not ok:
                    raise RuntimeError("JPEG encoding failed")
                self.jpeg = {"op": "frame", "jpeg": base64.b64encode(buf.tobytes()).decode("ascii"),
                             "w": int(w), "h": int(h)}
                if not self.streamed:
                    self.streamed = True
                    print(f"camera: sending {w}x{h} images to the GUI")
            except Exception as e:
                self.set_camera_error(f"image could not be sent: {e}")
        if self.show_window:
            h = frame.shape[0]
            cv2.imshow("camera", frame if h <= 720 else cv2.resize(frame, (720, 720)))
            cv2.waitKey(1)               # lets OpenCV draw the window

    def set_camera_error(self, msg):
        if msg != self.camera_error:
            print("camera error:", msg)
        self.camera_error = msg

    def vision(self, frame):
        # AI inference while idle, ArUco markers / TCP height while the arm is still (draws on frame)
        import cv2
        from marker import detect_markers
        if self.moving is None and arm.inference is not None:
            self.poll_inference()
        arm.tcp_height = np.nan
        if arm.is_moving:
            arm.tcp_cam, arm.tcp_scr = None, None
        else:
            frame, vecs = detect_markers(arm.marker_ids, frame)
            for ch, vec in enumerate(vecs):
                if vec is None:
                    arm.marker_table[ch, :] = [np.nan] * 5
                else:
                    arm.marker_table[ch, :] = vec
                    arm.marker_table[ch, 2] = np.abs(arm.marker_table[ch, 2])   # z should be positive
            if arm.normal_vector is None:
                arm.normal_vector, arm.basis_point = arm.set_plane(vecs[:3])
            arm.tcp_cam, arm.tcp_scr, arm.tcp_height = arm.get_tcp()
            if arm.tcp_scr is not None:
                cv2.circle(frame, (int(arm.tcp_scr.x), int(arm.tcp_scr.y)), 10, (0, 0, 255), -1)
            _, _, cx, cy = self.det
            if time.time() - self.det_time < 1.0 and not np.isnan(cx):
                cv2.circle(frame, (int(cx), int(cy)), 20, (255, 0, 0), -1)

    def poll_inference(self):
        # give YOLO the latest camera image and keep its newest result
        # (Inference.get() hands each result out only once)
        if self.raw is None:
            return
        self.last_poll = time.time()
        det = infer_result(arm.inference.get(self.raw))
        if not np.isnan(det[2]):
            self.det, self.det_time = det, time.time()

    def state(self):
        joints = [round(float(servo_to_angle(ch, deg)), 1) for ch, deg in enumerate(servo_angles)]
        try:
            pose = forward_kinematics(servo_angles)
            pose = [round(float(v), 1) for v in pose[:3]]
        except Exception:
            pose = None
        msg = {"op": "state", "joints": joints, "pose": pose,
               "moving": self.moving is not None, "task": self.task, "hand": self.hand,
               "camera": "on" if self.use_camera else "off"}
        if self.camera_error:
            msg["camera_error"] = self.camera_error
        if self.task == "adjust_xy":
            h = arm.tcp_height
            msg["tcp_height"] = None if h is None or np.isnan(h) else round(float(h), 1)
        return msg

    async def flush(self):
        while self.outbox:
            await self.broadcast(self.outbox.pop(0))

    async def broadcast(self, msg):
        if not self.clients:
            return
        data = dumps(msg)
        await asyncio.gather(*(c.send(data) for c in list(self.clients)), return_exceptions=True)

    # ---- jog: move the TCP while a button is held ----
    def jog(self, d):
        pose = [float(v) for v in forward_kinematics(servo_angles)]   # x, y, z, phi, theta
        last = time.time()
        while True:
            now = time.time()
            dt, last = now - last, now
            new = list(pose)
            for key, (axis, sign) in JOG_MAP.items():
                v = d.get(key, 0)
                if v:
                    new["xyz".index(axis)] += sign * v * JOG_SPEED * dt
            rads = inverse_kinematics(new)
            if rads is not None:              # out of reach: stay where we are
                pose = new
                for ch, deg in enumerate(degree(rads)):
                    arm.set_angle(ch, deg)
            yield

    # ---- one command from the GUI ----
    def handle(self, msg):
        op = msg.get("op")
        if op == "hello":
            return
        if op == "stop":
            self.stop()
            return
        if op == "jog_stop":
            if self.task == "jog":
                self.stop()
            return
        if op == "gripper" and self.task == "grab":
            return    # the GUI's pick animation also opens/closes its claw; arm.grab() does the real one
        if op in ("home", "gripper", "jog_start", "pick", "adjust_xy", "detect") and self.moving is not None and self.task != "jog":
            raise RuntimeError(f"busy ({self.task}); press STOP first")
        if op == "home":
            self.start("ready", arm.move_to_ready())
        elif op == "gripper":
            close = msg.get("state") == "close"
            self.hand = "close" if close else "open"
            self.start("hand", arm.close_hand() if close else arm.open_hand())
        elif op == "jog_start":
            self.start("jog", self.jog({k: msg.get(k, 0) for k in ("dx", "dy", "dz")}))
        elif op == "detect":
            self.detect()
        elif op == "adjust_xy":
            self.adjust_xy()
        elif op == "pick":
            if self.work is None or any(math.isnan(v) for v in self.work):
                raise RuntimeError("no work detected yet: press AI")
            self.start("grab", arm.grab(*self.work))
        # movej / movel / jog / detections / calibration / delivered / reset:
        # GUI animation and bookkeeping only. The real path comes from arm.grab().

    def adjust_xy(self):
        # arm.py "Reset" + "Adjust XY": measure the base plane again, then calibrate_xy()
        # moves the TCP over 2 x 2 points twice, lowers it to PLACE_Z using the marker
        # height and fits screen -> arm coordinates. The result goes to params["hand-eye"].
        if not self.use_camera:
            raise RuntimeError("camera is off (server started with --no-camera)")
        arm.plane_points.clear()
        arm.normal_vector, arm.basis_point = None, None
        self.last_frame = 0.0
        self.start("adjust_xy", arm.calibrate_xy())

    def detect(self):
        # arm.py "AI": start YOLO (infer.Inference) if needed, then wait for a detection
        if not self.use_camera:
            raise RuntimeError("camera is off (server started with --no-camera)")
        if "hand-eye" not in self.params:
            raise RuntimeError("no hand-eye calibration: press CALIB (Adjust XY) first")
        if arm.inference is None:
            print("AI: starting inference (infer.Inference) ...")
            from infer import Inference
            arm.inference = Inference()
            self.load_class_names()
        self.start("detect", self.detect_task())

    def detect_task(self):
        start = time.time()
        while time.time() - self.det_time > DETECT_FRESH:
            if time.time() - start > DETECT_TIMEOUT:
                print("AI: nothing detected")
                self.outbox.append({"op": "detections", "results": [], "note": "nothing detected"})
                return
            if time.time() - self.last_poll >= 0.1:
                self.poll_inference()
            yield
        class_id, conf, sx, sy = self.det
        ax, ay, az = (float(v) for v in arm.get_arm_xyz_from_screen(sx, sy))
        self.work = (sx, sy, ax, ay, az)
        color, hsv = block_color(self.raw, sx, sy)
        label = self.class_names.get(class_id, "")
        print(f"AI: class {class_id} {label!r} ({conf:.2f}), {color} at screen ({sx:.0f}, {sy:.0f}), "
              f"arm ({ax:.1f}, {ay:.1f}, {az:.1f}) mm, HSV {hsv}")
        self.outbox.append({"op": "detections",
                            "results": [{"class_id": class_id, "label": label, "conf": round(conf, 3),
                                         "scr": [round(sx), round(sy)], "color": color, "hsv": hsv,
                                         "pos_mm": {"x": round(ax, 1), "y": round(ay, 1), "z": round(az, 1)}}]})

    def load_class_names(self):
        # class names of the YOLO model, for the GUI (or "class-names" in data/arm.json)
        if self.class_names:
            return

        def work():
            try:
                import infer
                from ultralytics import YOLO
                self.class_names = {int(k): str(v) for k, v in YOLO(infer.MODEL_PATH).names.items()}
                print("AI classes:", self.class_names)
            except Exception as e:
                print("AI: class names not available:", e)
        threading.Thread(target=work, daemon=True).start()

    def close(self):
        self.stop()
        self.params["prev-servo"] = [float(v) for v in servo_angles]   # plain floats: numpy 2 keeps float32
        write_params(self.params)
        if arm.inference is not None:
            arm.inference.close()
        if self.use_camera:
            from camera import closeCamera
            closeCamera()


async def serve(robot, host, port):
    async def client(ws):
        robot.clients.add(ws)
        print(f"[+] GUI connected {ws.remote_address}")
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    await ws.send(dumps({"op": "error", "message": "not JSON"}))
                    continue
                mid = msg.get("id")
                print("<-", json.dumps(msg, ensure_ascii=False))
                try:
                    reply = robot.handle(msg)
                    await ws.send(dumps({"op": "ack", "id": mid}))
                    if reply:
                        await ws.send(dumps(reply))
                    if msg.get("op") == "hello":
                        await ws.send(dumps(robot.state()))
                except Exception as e:
                    print("   error:", e)
                    await ws.send(dumps({"op": "error", "id": mid, "message": str(e)}))
        except websockets.ConnectionClosed:
            pass
        finally:
            robot.clients.discard(ws)
            if robot.task == "jog":     # never keep jogging without a GUI holding the button
                robot.stop()
            print(f"[-] GUI disconnected {ws.remote_address}")

    async with websockets.serve(client, host, port):
        print(f"uroarm server listening on ws://{host}:{port}")
        print("camera:", "on (images go to the GUI's CAMERA panel)" if robot.use_camera else "off (--no-camera)")
        await robot.run()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-camera", action="store_true", help="run without camera and AI")
    ap.add_argument("--window", action="store_true", help="also open arm.py's OpenCV \"camera\" window")
    a = ap.parse_args()
    robot = Robot(use_camera=not a.no_camera, show_window=a.window)
    try:
        asyncio.run(serve(robot, a.host, a.port))
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()


if __name__ == "__main__":
    main()
