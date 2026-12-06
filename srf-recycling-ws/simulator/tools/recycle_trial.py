#!/usr/bin/env python3
"""시뮬레이터에서 recycler 동작 하나씩을 진실값으로 검증한다 (시뮬레이터 + 웹 viz 가 떠 있어야 한다).

  tools/.venv/bin/python simulator/tools/recycle_trial.py pick [--distance 0.45] [--repeat 1]

pick: 장면을 비우고 (물품·박스 없음) 로봇 앞 distance m 에 물품 하나를 놓는다 (종류 × 서 있음/누움 × 방향).
      "<종류> 분리수거해" 를 보내고, 진실값(recycling/truth)에서 그 물품이 held 가 되면 성공 (그 자리에서 미션을 멈춘다).
결과: 경우마다 성공/실패와 recycler 의 마지막 단계·사유, 끝에 성공률.

deliver: 물품 하나를 놓고 미션을 끝까지 — 맞는 회수통 안에 들어갔나.
mission: 무작위 장면 (--seed, --items 개, 박스 포함) 에서 종류마다 "<종류> 분리수거해" 를 차례로 —
         그 종류가 다 맞는 회수통에 들어갔나 · 출발 자리로 돌아왔나 · 감점.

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
KOREAN = {"can": "캔 ", "pet": "페트 ", "paper": "종이 ", "all": ""}  # all: "분리수거해" (세 종류 모두 한 번에)
MAP = ROOT / "artifacts" / "maps" / "recycling_facility"


def load_map():
    """지도 (pgm + yaml): free(x, y) — 시뮬레이터 세계 좌표 = 지도 좌표"""
    import yaml
    from PIL import Image
    meta = yaml.safe_load((MAP / "map.yaml").read_text())
    image = Image.open(MAP / meta["image"])
    w, h = image.size
    pixels = image.load()
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]

    def free(x, y):
        u, v = int((x - ox) / res), h - 1 - int((y - oy) / res)
        return 0 <= u < w and 0 <= v < h and pixels[u, v] > 250  # 흰 칸 = 빈 곳
    return free


FREE = None


def clear_line(x0, y0, yaw, distance, margin=0.15):
    """로봇에서 yaw 쪽으로 distance 까지와 그 둘레 margin 이 다 빈 곳 (벽 너머·벽에 붙은 곳에 놓지 않게)"""
    c, s = math.cos(yaw), math.sin(yaw)
    for k in range(0, int((distance + margin) / 0.03) + 1):
        d = k * 0.03
        for side in (-margin, 0.0, margin):
            if not FREE(x0 + c * d - s * side, y0 + s * d + c * side):
                return False
    return True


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
    # 앞이 벽이면 (트랙 밖에 놓이면) 빈 쪽으로: 앞 → ±45° → ±90° → … 로봇은 찾기로 그쪽을 본다
    for turn in (0, 45, -45, 90, -90, 135, -135, 180):
        heading = r["yaw"] + math.radians(turn)
        if clear_line(r["x"], r["y"], heading, distance):
            break
    else:
        raise RuntimeError("로봇 둘레에 물체를 놓을 빈 곳이 없다")
    c, s = math.cos(heading), math.sin(heading)
    x, y = r["x"] + c * distance - s * lateral, r["y"] + s * distance + c * lateral
    call("sim/edit", {"action": "add", "kind": "item", "category": category, "x": x, "y": y})
    time.sleep(0.8)
    items = latest("recycling/truth")["items"]
    item = max(items, key=lambda i: i["id"])
    call("sim/edit", {"action": "rotate", "id": item["id"], "yaw": heading + yaw})
    call("sim/edit", {"action": "tip", "id": item["id"], "lying": lying})
    time.sleep(0.5)
    return item["id"]


def trial_pick(viz, category, distance, lateral, yaw, lying, limit=150.0):
    item_id = place(category, distance, lateral, yaw, lying)
    viz.rpc("recycle/start", {"text": KOREAN[category] + "분리수거해"})
    started = time.time()
    status = {}
    held = False  # 한 번이라도 들었나 (진실값)
    start = None  # 놓인 자리 — 들기 전에 얼마나 밀렸나 (로봇 몸·그리퍼가 밀고 나가면 커진다)
    pushed = 0.0
    while time.time() - started < limit:
        time.sleep(1.0)
        truth = latest("recycling/truth")
        for i in truth["items"]:
            if i["id"] != item_id:
                continue
            held = held or i["state"] == "held"
            if not held:
                start = start or (i["x"], i["y"])
                pushed = max(pushed, math.hypot(i["x"] - start[0], i["y"] - start[1]))
        try:
            status = latest("recycle/status", 3.0)
        except TimeoutError:
            pass
        if held or status.get("state") in ("done", "failed", "stopped"):
            break
    viz.rpc("recycle/stop", {})
    time.sleep(2.0)
    return held, status, pushed


def trial_deliver(viz, category, distance, yaw, lying, limit=600.0):
    """물품 하나를 놓고 미션을 끝까지: 맞는 회수통 안에 들어갔나 (진실값 state == bin · correct), 감점 (로봇 몸 ↔ 박스·벽)"""
    item_id = place(category, distance, 0.0, yaw, lying)
    before = latest("recycling/truth")["summary"]
    try:
        old_goal = latest("recycle/status", 3.0).get("goal_id")
    except TimeoutError:
        old_goal = None
    viz.rpc("recycle/start", {"text": KOREAN[category] + "분리수거해"})
    started = time.time()
    status, item = {}, {}
    while time.time() - started < limit:
        time.sleep(1.0)
        truth = latest("recycling/truth")
        item = next((i for i in truth["items"] if i["id"] == item_id), {})
        try:
            status = latest("recycle/status", 3.0)
        except TimeoutError:
            pass
        # 래치된 상태 토픽에는 지난 미션의 끝이 남아 있다 → 이번 미션(goal_id 가 바뀐 것)의 끝만 본다
        if status.get("goal_id") != old_goal and status.get("state") in ("done", "failed", "stopped"):
            break
    viz.rpc("recycle/stop", {})
    time.sleep(2.0)
    after = latest("recycling/truth")["summary"]
    return item, status, after["collisions"] - before["collisions"], time.time() - started


SIM_LOG = Path("/tmp/srf_recycling_ws_simulator.log")


def trial_mission(viz, seed, items, categories, scene, obstacles, log_dir, limit=1800.0):
    # robot_home: 로봇도 출발 칸으로 (경기처럼). 지난 장면이 못 돌아온 자리에서 시작하면 다음 장면도 함께 망가졌다 — 복귀는 장면 끝에 따로 잰다
    call("recycling/reset", {"seed": seed, "scene": scene, "target": "none", "items": items, "obstacles": obstacles, "robot_home": True})
    time.sleep(4.0)  # 위치 추정이 옮긴 자리를 받아들일 때까지
    truth = latest("recycling/truth")
    print(f"장면 seed {seed} {scene} · 물품 {' '.join(i['category'] for i in truth['items'])} · 박스 {len(truth['obstacles'])}", flush=True)
    ok_all = True
    for category in categories:
        log_from = SIM_LOG.stat().st_size if SIM_LOG.exists() else 0
        truth = latest("recycling/truth")
        start, before = truth["robot"], truth["summary"]
        try:
            old_goal = latest("recycle/status", 3.0).get("goal_id")
        except TimeoutError:
            old_goal = None
        viz.rpc("recycle/start", {"text": KOREAN[category] + "분리수거해"})
        started = time.time()
        status = {}
        while time.time() - started < limit:
            time.sleep(2.0)
            try:
                status = latest("recycle/status", 3.0)
            except TimeoutError:
                pass
            if status.get("goal_id") != old_goal and status.get("state") in ("done", "failed", "stopped"):
                break
        viz.rpc("recycle/stop", {})
        time.sleep(2.0)
        truth = latest("recycling/truth")
        mine = [i for i in truth["items"] if category == "all" or i["category"] == category]
        good = sum(1 for i in mine if i["state"] == "bin" and i.get("correct"))
        r = truth["robot"]
        home = math.hypot(r["x"] - start["x"], r["y"] - start["y"])
        hits = truth["summary"]["collisions"] - before["collisions"]
        if log_dir:  # 이번 미션 동안의 시뮬레이터 로그만 따로 (하나씩 면밀히 본다)
            Path(log_dir).mkdir(parents=True, exist_ok=True)
            with open(SIM_LOG, "rb") as f:
                f.seek(log_from)
                (Path(log_dir) / f"seed{seed}_box{obstacles}_{category}.log").write_bytes(f.read())
        done = good == len(mine) and home < 0.25
        ok_all = ok_all and done
        print(f"{'성공' if done else '실패'}  {category:5s} 넣음 {good}/{len(mine)}  "
              f"{' '.join(i['state'] + ('(' + str(i.get('bin')) + ')' if i.get('bin') else '') for i in mine)}  "
              f"복귀 {home:.2f} m  감점 {hits}  {time.time() - started:4.0f}s  · {status.get('state')}/{status.get('phase', '-')}: {status.get('detail', '')}",
              flush=True)
    return ok_all


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=["pick", "deliver", "mission"])
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--items", type=int, default=3)
    parser.add_argument("--scene", default="normal")
    parser.add_argument("--obstacles", type=int, default=0, help="박스 수 (-1 = seed 로 1~3)")
    parser.add_argument("--log-dir", default="")
    parser.add_argument("--distance", type=float, default=0.45)
    parser.add_argument("--categories", default="can,pet,paper")
    parser.add_argument("--repeat", type=int, default=1)
    args = parser.parse_args()
    global FREE
    FREE = load_map()
    viz = Viz()
    if args.what == "mission":
        results = [trial_mission(viz, args.seed + k, args.items, args.categories.split(","), args.scene, args.obstacles, args.log_dir) for k in range(args.repeat)]
        print(f"미션 성공 {sum(results)}/{len(results)}")
        return 0
    cases = []
    for category in args.categories.split(","):
        for lying in (False, True):
            for yaw in ((0.0,) if not lying else (0.0, math.pi / 2, math.pi / 4)):  # 누운 것: 팔 방향 · 가로 · 비스듬히
                cases.append((category, lying, yaw))
    if args.what == "deliver":
        ok = 0
        for category, lying, yaw in cases:
            item, status, hits, took = trial_deliver(viz, category, args.distance, yaw, lying)
            good = item.get("state") == "bin" and item.get("correct") is True
            ok += good
            print(f"{'성공' if good else '실패'}  {category:5s} {'누움' if lying else '서 있음'} 방향 {math.degrees(yaw):4.0f}°  물품 {item.get('state')}"
                  f"{'(' + str(item.get('bin')) + ')' if item.get('bin') else ''}  감점 {hits}  {took:4.0f}s  · {status.get('state')}/{status.get('phase', '-')}: {status.get('detail', '')}",
                  flush=True)
        print(f"넣기 성공 {ok}/{len(cases)}")
        return 0
    ok = 0
    total = 0
    for _ in range(args.repeat):
        for category, lying, yaw in cases:
            held, status, pushed = trial_pick(viz, category, args.distance, 0.0, yaw, lying)
            total += 1
            ok += held
            print(f"{'성공' if held else '실패'}  {category:5s} {'누움' if lying else '서 있음'} 방향 {math.degrees(yaw):4.0f}°  밀림 {pushed * 100:4.1f} cm"
                  f"  · {status.get('phase', '-')}: {status.get('detail', '')}", flush=True)
    print(f"집기 성공 {ok}/{total}")


if __name__ == "__main__":
    sys.exit(main())
