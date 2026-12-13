#!/usr/bin/env python3
"""Mock robot WebSocket server for the 2000万パワーズ controller.

Run:   pip install websockets && python tools/mock_robot_server.py [--port 8765]
Then:  open index.html and press CONNECT (or open index.html?ws=ws://localhost:8765).

It prints every command it receives, answers each one with {"op":"ack","id":N},
and answers ops it does not know with {"op":"error",...}. Replace handle() with
calls to your real arm driver.
"""
import argparse
import asyncio
import json

import websockets

KNOWN = {"hello", "pick", "movej", "movel", "gripper", "jog", "jog_start", "jog_stop", "home", "stop",
         "delivered", "reset", "detect", "detections", "calibration"}


async def handle(ws):
    peer = ws.remote_address
    print(f"[+] controller connected {peer}")
    try:
        async for raw in ws:
            try:
                msg = json.loads(raw)
            except json.JSONDecodeError:
                await ws.send(json.dumps({"op": "error", "message": "not JSON"}))
                continue
            op, mid = msg.get("op"), msg.get("id")
            print(f"<- {json.dumps(msg, ensure_ascii=False)}")
            if op not in KNOWN:
                await ws.send(json.dumps({"op": "error", "id": mid, "message": f"unknown op {op!r}"}))
                continue
            # TODO: drive the real arm here (servo driver, ROS, serial, ...)
            await ws.send(json.dumps({"op": "ack", "id": mid}))
            if op == "hello":
                await ws.send(json.dumps({"op": "state", "robot": "mock-arm", "ready": True}))
    except websockets.ConnectionClosed:
        pass
    print(f"[-] controller disconnected {peer}")


async def main(host, port):
    async with websockets.serve(handle, host, port):
        print(f"mock robot listening on ws://{host}:{port}")
        await asyncio.Future()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    asyncio.run(main(a.host, a.port))
