#!/usr/bin/env python3
"""스킬 시험 (트래킹 · 다가가기) — 시뮬레이터 + 웹 viz 가 떠 있어야 한다. 진실값 (recycling/truth) 으로 잰다.

  SRF_ROBOT=127.0.0.1:9700 python3 simulator/tools/skill_trial.py track --viz 8097 [--cases still,move,turn25,turn50,far80,far100]
  SRF_ROBOT=127.0.0.1:9700 python3 simulator/tools/skill_trial.py approach --viz 8097

track: 로봇 앞에 캔 하나 → {"skill":"track"} → 경우마다 (정지 0.3 · 0.5 m · 물체 옮김 · 몸 회전 0.25/0.5 rad/s · 먼 물체 0.8/1.0 m) 돌리고 중지 →
       스킬 결과의 시험 숫자 (+ 250 px 안 비율 · 놓침 · 관절 튐 · 최대 관절 속도). 검출 버림은 시뮬을 SRF_SIM_DETECT_DROP=0.65 로 띄워 다시.
approach: 물품 10개 (선 것 5 · 누운 것 5) 를 하나씩 놓고 {"skill":"approach"} → 진실값으로 물체의 몸 기준 자리 · 거리 차이 · 각 오차.
"""
import argparse
import json
import math
import os
import struct
import sys
import time
from pathlib import Path

import websocket

sys.path.insert(0, str(Path(__file__).resolve().parent))
import recycle_trial as rt  # noqa: E402  (srf 명령줄 · 지도 빈 곳 · 장면 비우기를 같이 쓴다)

ROOT = Path(__file__).resolve().parents[2]
rt.SRF = ROOT.parent / "srf" / "build" / "tools" / "srf" / "srf"
VIZ = "ws://127.0.0.1:8080/ws"


def rpc(method, params):
    ws = websocket.create_connection(VIZ, timeout=30)
    try:
        ws.send(json.dumps({"id": 1, "method": method, "params": params}))
        while True:
            m = ws.recv()
            if isinstance(m, str) and m.startswith('{"id":1,'):
                return json.loads(m)
    finally:
        ws.close()


class Twist:
    """viz 웹소켓으로 cmd_vel_teleop (teleop.js 와 같은 바이너리)"""

    def __init__(self):
        self.ws = websocket.create_connection(VIZ, timeout=30)

    def send(self, linear, angular):
        topic = b"cmd_vel_teleop"
        self.ws.send_binary(bytes([2]) + struct.pack("<H", len(topic)) + topic + bytes([1]) + struct.pack("<6d", linear, 0, 0, 0, 0, angular))

    def run(self, angular, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.send(0.0, angular)
            time.sleep(0.05)
        self.send(0.0, 0.0)


def skill(name):
    for s in rt.latest("skills/status")["skills"]:
        if s["name"] == name:
            return s
    return {}


def start(payload, wait_done=False, limit=120.0):
    for _ in range(20):
        r = rpc("recycle/start", payload)
        if r.get("result", {}).get("accepted"):
            break
        time.sleep(1.0)
    else:
        raise RuntimeError("거부: %s" % r)
    time.sleep(1.5)
    if not wait_done:
        return None
    end = time.time() + limit
    while time.time() < end:
        s = skill(payload["skill"])
        if s.get("state") != "사용중":
            return s
        time.sleep(1.0)
    rpc("skills/stop", {"skill": payload["skill"]})
    time.sleep(2.0)
    return skill(payload["skill"])


def clear_scene():
    rt.call("recycling/reset", {"items": 0, "obstacles": 0, "robot_home": True})
    time.sleep(1.5)
    truth = rt.latest("recycling/truth")
    for _ in truth.get("obstacles", []):
        rt.call("sim/edit", {"action": "remove", "kind": "obstacle", "index": 0})
    for item in truth.get("items", []):
        rt.call("sim/edit", {"action": "remove", "kind": "item", "id": item["id"]})
    time.sleep(0.5)
    return rt.latest("recycling/truth")


def place(category, distance, lateral, yaw, lying):
    truth = clear_scene()
    r = truth["robot"]
    c, s = math.cos(r["yaw"]), math.sin(r["yaw"])
    x, y = r["x"] + c * distance - s * lateral, r["y"] + s * distance + c * lateral
    rt.call("sim/edit", {"action": "add", "kind": "item", "category": category, "x": x, "y": y})
    time.sleep(0.8)
    item = max(rt.latest("recycling/truth")["items"], key=lambda i: i["id"])
    rt.call("sim/edit", {"action": "rotate", "id": item["id"], "yaw": r["yaw"] + yaw})
    rt.call("sim/edit", {"action": "tip", "id": item["id"], "lying": lying})
    time.sleep(0.5)
    return item["id"], (x, y)


def relative(item_id):
    truth = rt.latest("recycling/truth")
    r = truth["robot"]
    i = next(i for i in truth["items"] if i["id"] == item_id)
    dx, dy = i["x"] - r["x"], i["y"] - r["y"]
    c, s = math.cos(r["yaw"]), math.sin(r["yaw"])
    x, y = c * dx + s * dy, -s * dx + c * dy
    if i["lying"]:
        err = math.remainder(i["yaw"] - r["yaw"], math.pi)  # 긴 축 ↔ 몸 앞
    else:
        err = math.atan2(y, x)
    return x, y, math.degrees(err), i


def track_cases(cases):
    rows = []
    for case in cases:
        distance = {"d30": 0.30, "d50": 0.50, "far80": 0.80, "far100": 1.00}.get(case, 0.45)
        item_id, (ix, iy) = place("can", distance, 0.05, 0.0, False)
        start({"skill": "pose", "name": "cruise"}, wait_done=True)
        payload = {"skill": "track"}
        if case.startswith("far") or case == "d30":  # 먼 것 · 발밑 것은 + 둘레 (acquire_px) 밖에 비친다 — 트랙 id 로 대상을 준다
            start(payload)
            time.sleep(3.0)
            ids = []
            for _ in range(10):
                seen = rt.latest("object_detector/seen")
                ids = [o["track"]["id"] for o in seen.get("objects", []) if o.get("category") in ("can", "pet", "paper") and isinstance(o.get("track"), dict)]
                if ids:
                    break
                time.sleep(0.5)
            rpc("skills/stop", {"skill": "track"})
            time.sleep(2.5)
            if ids:
                payload["target"] = ids[0]
        start(payload)
        time.sleep(4.0)  # 잡을 시간
        if case == "move":  # 물체를 옆으로 15 cm 왔다 갔다 (2 cm 씩 · 0.2 s)
            r = rt.latest("recycling/truth")["robot"]
            px, py = -math.sin(r["yaw"]), math.cos(r["yaw"])
            for k in range(60):
                off = 0.15 * math.sin(2 * math.pi * k / 30.0)
                rt.call("sim/edit", {"action": "move", "kind": "item", "id": item_id, "x": ix + px * off, "y": iy + py * off})
                time.sleep(0.2)
        elif case.startswith("turn"):
            w = 0.25 if case == "turn25" else 0.5
            t = 1.0 / w  # 한쪽 1 rad
            tw = Twist()
            for _ in range(2):
                tw.run(w, t)
                tw.run(-w, 2 * t)
                tw.run(w, t)
            tw.ws.close()
        else:
            time.sleep(15.0)
        time.sleep(2.0)
        rpc("skills/stop", {"skill": "track"})
        time.sleep(2.5)
        res = skill("track").get("result", {})
        rows.append((case, res))
        res["distance"] = distance
        print("%-7s 장 %3s 본 %3s +250안 %5.1f%% (본 것 중 %5.1f%%) 놓침 %s 튐 %s 최대 관절 %.2f rad/s" % (
            case, res.get("frames"), res.get("seen"), 100 * res.get("in_cross_ratio", 0), 100 * res.get("in_cross_of_seen", 0),
            res.get("lost"), res.get("jumps"), res.get("max_joint_speed", 0)), flush=True)
    return rows


APPROACH = [  # 종류 · 거리 · 옆 · 놓는 방향 (몸 앞 기준) · 누움
    ("can", 0.50, 0.10, 0.0, False), ("pet", 0.60, -0.10, 0.0, False), ("paper", 0.45, 0.0, 0.0, False),
    ("can", 0.70, 0.20, 0.0, False), ("pet", 0.50, 0.0, 0.0, False),
    ("can", 0.50, 0.0, 0.0, True), ("pet", 0.55, 0.05, math.pi / 2, True), ("paper", 0.50, -0.05, math.pi / 4, True),
    ("can", 0.60, 0.10, math.pi / 2, True), ("pet", 0.50, 0.0, math.pi / 6, True),
]


def approach_cases(standoff):
    rows = []
    for category, distance, lateral, yaw, lying in APPROACH:
        item_id, _ = place(category, distance, lateral, yaw, lying)
        start({"skill": "pose", "name": "cruise"}, wait_done=True)
        t0 = time.time()
        s = start({"skill": "approach", "target": "", "standoff_m": standoff}, wait_done=True, limit=150.0)
        took = time.time() - t0
        x, y, err, item = relative(item_id)
        res = s.get("result", {})
        rows.append(dict(category=category, lying=lying, yaw0=round(math.degrees(yaw)), state=s.get("state"), x=x, y=y, gap=x - standoff, err=err,
                         took=took, staged=res.get("staged"), skill=res))
        print("%-5s %-2s 놓은각 %3d° → %s  진실: x %.3f y %+.3f (거리차 %+.3f) 각 %+5.1f° · 스킬 x %s y %s 각 %s · %.0f s · cell %s %s" % (
            category, "누" if lying else "선", round(math.degrees(yaw)), s.get("state"), x, y, x - standoff, err, res.get("x"), res.get("y"),
            res.get("yaw_err_deg"), took, res.get("staged"), "" if s.get("state") == "완료" else res.get("error", "")), flush=True)
    return rows


def main():
    global VIZ
    p = argparse.ArgumentParser()
    p.add_argument("what", choices=["track", "approach"])
    p.add_argument("--viz", type=int, default=8080)
    p.add_argument("--cases", default="d30,d50,move,turn25,turn50,far80,far100")
    p.add_argument("--standoff", type=float, default=0.22)
    p.add_argument("--out")
    a = p.parse_args()
    VIZ = "ws://127.0.0.1:%d/ws" % a.viz
    rt.FREE = rt.load_map()
    rows = track_cases(a.cases.split(",")) if a.what == "track" else approach_cases(a.standoff)
    if a.out:
        Path(a.out).write_text(json.dumps(rows, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
