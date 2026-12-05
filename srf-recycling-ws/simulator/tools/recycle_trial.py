#!/usr/bin/env python3
"""시뮬레이터에서 recycler 동작 하나씩을 진실값으로 검증한다 (시뮬레이터 + 웹 viz 가 떠 있어야 한다).

  tools/.venv/bin/python simulator/tools/recycle_trial.py pick [--distance 0.45] [--repeat 1]

pick: 장면을 비우고 (물품·박스 없음) 로봇 앞 distance m 에 물품 하나를 놓는다 (종류 × 서 있음/누움 × 방향).
      "<종류> 분리수거해" 를 보내고, 진실값(recycling/truth)에서 그 물품이 held 가 되면 성공 (그 자리에서 미션을 멈춘다).
결과: 경우마다 성공/실패와 recycler 의 마지막 단계·사유, 끝에 성공률.

서비스·토픽은 srf 명령줄 도구 (srf service call · srf topic echo), 미션은 웹 viz RPC (recycle/start|stop) 로 부른다.
"""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import websocket

ROOT = Path(__file__).resolve().parents[2]
SRF = ROOT.parent / "srf" / "build-mac" / "tools" / "srf" / "srf"
KOREAN = {"can": "캔", "pet": "페트", "paper": "종이"}


def call(service, payload):
    out = subprocess.run([str(SRF), "service", "call", service, json.dumps(payload)], capture_output=True, text=True, timeout=20)
    return out.stdout


def latest(topic, timeout=8.0):
    """토픽 한 개 (JSON 줄)"""
    proc = subprocess.Popen([str(SRF), "topic", "echo", topic], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    deadline = time.time() + timeout
    try:
        while time.time() < deadline:
            line = proc.stdout.readline()
            if line.startswith("{"):
                return json.loads(line)
    finally:
        proc.kill()
    raise TimeoutError(topic)


class Viz:
    """웹 viz RPC. 오래 쉰 연결은 viz 가 끊으므로 부를 때마다 새로 연결한다."""

    def rpc(self, method, params):
        ws = websocket.create_connection("ws://127.0.0.1:8080/ws", timeout=30)
        try:
            ws.send(json.dumps({"id": 1, "method": method, "params": params}))
            while True:
                m = ws.recv()
                if isinstance(m, str) and m.startswith('{"id":1,'):
                    return json.loads(m)
        finally:
            ws.close()


def clear_scene():
    call("recycling/reset", {"items": 0})
    time.sleep(1.0)
    truth = latest("recycling/truth")
    for _ in truth.get("obstacles", []):
        call("sim/edit", {"action": "remove", "kind": "obstacle", "index": 0})
    for item in truth.get("items", []):  # 일반 장면은 대상을 하나 꼭 놓는다 → 지운다
        call("sim/edit", {"action": "remove", "kind": "item", "id": item["id"]})
    time.sleep(0.5)
    return latest("recycling/truth")


def place(category, distance, lateral, yaw, lying):
    truth = clear_scene()
    r = truth["robot"]
    c, s = math.cos(r["yaw"]), math.sin(r["yaw"])
    x, y = r["x"] + c * distance - s * lateral, r["y"] + s * distance + c * lateral
    call("sim/edit", {"action": "add", "kind": "item", "category": category, "x": x, "y": y})
    time.sleep(0.8)
    items = latest("recycling/truth")["items"]
    item = max(items, key=lambda i: i["id"])
    call("sim/edit", {"action": "rotate", "id": item["id"], "yaw": r["yaw"] + yaw})
    call("sim/edit", {"action": "tip", "id": item["id"], "lying": lying})
    time.sleep(0.5)
    return item["id"]


def trial_pick(viz, category, distance, lateral, yaw, lying, limit=150.0):
    item_id = place(category, distance, lateral, yaw, lying)
    viz.rpc("recycle/start", {"text": KOREAN[category] + " 분리수거해"})
    started = time.time()
    status = {}
    held = False  # 한 번이라도 들었나 (진실값)
    while time.time() - started < limit:
        time.sleep(1.0)
        truth = latest("recycling/truth")
        held = held or any(i["id"] == item_id and i["state"] == "held" for i in truth["items"])
        try:
            status = latest("recycle/status", 3.0)
        except TimeoutError:
            pass
        if held or status.get("state") in ("done", "failed", "stopped"):
            break
    viz.rpc("recycle/stop", {})
    time.sleep(2.0)
    return held, status


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=["pick"])
    parser.add_argument("--distance", type=float, default=0.45)
    parser.add_argument("--categories", default="can,pet,paper")
    parser.add_argument("--repeat", type=int, default=1)
    args = parser.parse_args()
    viz = Viz()
    cases = []
    for category in args.categories.split(","):
        for lying in (False, True):
            for yaw in ((0.0,) if not lying else (0.0, math.pi / 2, math.pi / 4)):  # 누운 것: 팔 방향 · 가로 · 비스듬히
                cases.append((category, lying, yaw))
    ok = 0
    total = 0
    for _ in range(args.repeat):
        for category, lying, yaw in cases:
            held, status = trial_pick(viz, category, args.distance, 0.0, yaw, lying)
            total += 1
            ok += held
            print(f"{'성공' if held else '실패'}  {category:5s} {'누움' if lying else '서 있음'} 방향 {math.degrees(yaw):4.0f}°"
                  f"  · {status.get('phase', '-')}: {status.get('detail', '')}", flush=True)
    print(f"집기 성공 {ok}/{total}")


if __name__ == "__main__":
    sys.exit(main())
