#!/usr/bin/env python3
"""WebSocket server that lets the 2000万パワーズ web GUI drive a uroarm robot arm.

It takes the place of the PySimpleGUI window in uroarm's arm.py
(https://github.com/teatime77/uroarm). The motion code of arm.py is reused as is
(move_to_ready, open_hand / close_hand, grab, move_xyz, ...), so the servo
settings, kinematics and hand-eye calibration in data/arm.json behave the same.

Setup
  1. Copy this file into the uroarm folder (next to arm.py, servo.py, kinematics.py).
  2. pip install websockets
  3. python uroarm_server.py              (add --no-camera to run without camera / AI)
  4. Open the web GUI and press CONNECT (ws://localhost:8765), or open it with
     ?ws=ws://<robot-pc>:8765

Commands from the GUI (JSON, one per frame) and what this server does with them
  hello                 reply with the current state
  home                  arm.py "Ready": move_to_ready()
  stop                  stop the current motion at once (servos hold where they are)
  gripper open/close    open_hand() / close_hand()
  jog_start dx,dy,dz    move the TCP continuously (-1/0/1 per axis) until jog_stop
  jog_stop              end the jog
  detect                arm.py "AI": start inference, reply with the work position
  pick                  arm.py "Grab": grab() using the latest AI detection
  movej / movel / jog / detections / calibration / delivered / reset
                        GUI-side animation and bookkeeping: logged, not executed

Messages to the GUI
  ack {id}                       every command that arrived
  error {id, message}            a command could not be done
  state {joints, pose, moving, task, hand}   5 times a second
  detections {results:[{scr, pos_mm}]}       answer to detect
  done {task}                    a motion task finished (ready, grab, hand, ...)
"""
import argparse
import asyncio
import json
import math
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

# GUI D-pad / Z direction -> uroarm TCP axes (x: reach forward, y: sideways, z: up).
# Flip a sign here if a button moves the arm the wrong way on your setup.
JOG_MAP = {
    "dx": ("y", -1.0),   # D-pad right -> -y
    "dy": ("x", -1.0),   # D-pad up (dy=-1) -> +x (away from the base)
    "dz": ("z", -1.0),   # Z down (dz=+1) -> -z
}


class Robot:
    def __init__(self, use_camera):
        self.params = read_params()
        arm.params = self.params          # arm.py functions read these module globals
        arm.is_moving = False
        arm.frame = None
        arm.inference = None
        init_servo(self.params)
        self.use_camera = use_camera
        if use_camera:
            from camera import initCamera
            initCamera(self.params)
        self.moving = None                # current motion generator (like arm.py's `moving`)
        self.task = None
        self.hand = None
        self.work = None                  # last AI detection: (scr_x, scr_y, arm_x, arm_y, arm_z)
        self.last_frame = 0.0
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
                except StopIteration:
                    task = self.task
                    self.moving, self.task = None, None
                    self.params["prev-servo"] = [float(v) for v in servo_angles]   # plain floats: numpy 2 keeps float32
                    write_params(self.params)
                    await self.broadcast({"op": "done", "task": task})
                except Exception as e:  # keep serving if one motion fails
                    task = self.task
                    self.stop()
                    await self.broadcast({"op": "error", "message": f"{task}: {e}"})
            if self.use_camera and arm.inference is not None and self.moving is None:
                self.poll_camera()
            now = time.time()
            if now - last_state >= STATE_EVERY:
                last_state = now
                try:
                    await self.broadcast(self.state())
                except Exception as e:  # a bad state message must not stop the motion loop
                    print("state error:", e)
            await asyncio.sleep(TICK)

    def poll_camera(self):
        if time.time() - self.last_frame < 0.1:
            return
        from camera import getCameraFrame
        self.last_frame = time.time()
        arm.frame = getCameraFrame()
        arm.inference.get(arm.frame)

    def state(self):
        joints = [round(float(servo_to_angle(ch, deg)), 1) for ch, deg in enumerate(servo_angles)]
        try:
            pose = forward_kinematics(servo_angles)
            pose = [round(float(v), 1) for v in pose[:3]]
        except Exception:
            pose = None
        return {"op": "state", "joints": joints, "pose": pose,
                "moving": self.moving is not None, "task": self.task, "hand": self.hand}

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
        if op in ("home", "gripper", "jog_start", "pick") and self.moving is not None and self.task != "jog":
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
            return self.detect()
        elif op == "pick":
            if self.work is None:
                self.detect()
            if self.work is None or any(math.isnan(v) for v in self.work):
                raise RuntimeError("no work detected yet: press AI and wait, then GRAB")
            self.start("grab", arm.grab(*self.work))
        # movej / movel / jog / detections / calibration / delivered / reset:
        # GUI animation and bookkeeping only. The real path comes from arm.grab().

    def detect(self):
        if not self.use_camera:
            raise RuntimeError("camera is off (server started with --no-camera)")
        if "hand-eye" not in self.params:
            raise RuntimeError("no hand-eye calibration: run 'Adjust XY' in arm.py once")
        if arm.inference is None:
            from infer import Inference
            arm.inference = Inference()
        self.last_frame = 0.0
        self.poll_camera()
        work = arm.get_arm_xyz_of_work()   # (scr_x, scr_y, arm_x, arm_y, arm_z), NaN until ready
        if any(math.isnan(v) for v in work):
            return {"op": "detections", "results": [], "note": "model warming up; press AI again"}
        self.work = tuple(float(v) for v in work)
        sx, sy, ax, ay, az = self.work
        return {"op": "detections",
                "results": [{"scr": [round(sx), round(sy)],
                             "pos_mm": {"x": round(ax, 1), "y": round(ay, 1), "z": round(az, 1)}}]}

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
        await robot.run()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-camera", action="store_true", help="run without camera and AI")
    a = ap.parse_args()
    robot = Robot(use_camera=not a.no_camera)
    try:
        asyncio.run(serve(robot, a.host, a.port))
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()


if __name__ == "__main__":
    main()
