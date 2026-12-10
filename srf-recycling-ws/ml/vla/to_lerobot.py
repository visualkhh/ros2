#!/usr/bin/env python3
"""시뮬 시범 (srf_recycling_ws_vla_demos 출력) → LeRobot 데이터셋 (SmolVLA 학습용).

    ml/vla/.venv/bin/python ml/vla/to_lerobot.py artifacts/datasets/vla/v10 --out artifacts/datasets/vla/v10-lerobot

- 성공한 회차만 쓴다 (선생이 실패한 행동은 배우면 안 된다)
- --format (FORMATS):
  pick (기본, vla_demos --pick-only): 몸은 서 있고 팔로만 집는다
    카메라 2: realsense (640x360 RGB) · depth (640x360, color 에 맞춘 것 → 가까울수록 밝은 3채널, 0 = 값 없음)
    state 9: 관절 4 + 그리퍼 위치 · 그리퍼 전류 (쥐었나 — 조교 close 가 이 전류로 판정) · 대상 xyz (base_link, 실기에서는 검출 · 트래킹 → 학습 때 잡음)
    action 6: joint1~4 · gripper · done (엔진 vla_pilot 이 done 으로 끝낸다)
  v10 (smolvla-v10 이 배운 옛 꼴): 카메라 3 (pi 는 시뮬에서 빠져 검정) · state 13 · action 8 (v · w · 관절 4 · 그리퍼 · done)
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np
from PIL import Image

FORMATS = {
    "pick": {"state": ["j1", "j2", "j3", "j4", "grip", "cur_grip", "target_x", "target_y", "target_z"],
             "action": ["j1", "j2", "j3", "j4", "grip", "done"],
             "cameras": {"realsense": (360, 640), "depth": (360, 640)}},
    "v10": {"state": ["j1", "j2", "j3", "j4", "grip", "cur_j1", "cur_j2", "cur_j3", "cur_j4", "cur_grip", "odom_v", "odom_w", "front_m"],
            "action": ["v", "w", "j1", "j2", "j3", "j4", "grip", "done"],
            "cameras": {"realsense": (360, 640), "pi": (300, 400), "depth": (240, 424)}},
}
STATE_NAMES, ACTION_NAMES, CAMERAS = (FORMATS["v10"][k] for k in ("state", "action", "cameras"))  # 옛 이름 (v10)
DEPTH_FAR_MM = 2000.0
# 대상 xyz 잡음 (m): 회차마다 치우침 + 스텝마다 흔들림 — 실기 검출 · 트래킹 오차 흉내
TARGET_BIAS_M, TARGET_JITTER_M = 0.02, 0.005


def state_vector(s, fmt="v10", target_noise=(0.0, 0.0, 0.0)):
    arm = s["state"]["arm"]
    if fmt == "pick":
        target = [v + n for v, n in zip(s["truth"]["target_xyz"], target_noise)]
        return np.asarray(arm["position"][:5] + [arm["current"][4]] + target, dtype=np.float32)
    return np.asarray(arm["position"][:5] + arm["current"][:5] +
                      [s["state"]["odom"]["v"], s["state"]["odom"]["w"], min(3.0, s["state"]["scan_front_min"] or 3.0)],
                      dtype=np.float32)


def action_vector(s, fmt="v10"):
    a = s["action"]
    done = 1.0 if a.get("done") else 0.0
    if fmt == "pick":
        return np.asarray([*a["joints"], a["gripper"], done], dtype=np.float32)
    return np.asarray([a["v"], a["w"], *a["joints"], a["gripper"], done], dtype=np.float32)


def load_rgb(path, shape, last):
    if path is not None and path.exists():
        image = np.asarray(Image.open(path).convert("RGB"))
        if image.shape[:2] == shape:
            return image
    return last if last is not None else np.zeros((*shape, 3), np.uint8)  # 첫 프레임 전이면 검정, 빠지면 앞 프레임


def load_depth(path, shape, last):
    if path is None or not path.exists():
        return last if last is not None else np.zeros((*shape, 3), np.uint8)
    image = Image.open(path)
    if image.size != (shape[1], shape[0]):  # 옛 v10 꼴은 424x240 — 지금 시범 depth 는 640x360
        image = image.resize((shape[1], shape[0]), Image.NEAREST)
    d = np.asarray(image).astype(np.float32)
    v = np.where(d > 0, np.clip(1.0 - d / DEPTH_FAR_MM, 0.0, 1.0) * 255.0, 0.0).astype(np.uint8)
    return np.repeat(v[..., None], 3, axis=2)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("src", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--repo-id", default="local/srf_pick")
    p.add_argument("--format", choices=sorted(FORMATS), default="pick", help="입출력 꼴 (FORMATS)")
    p.add_argument("--seed", type=int, default=0, help="대상 xyz 잡음 난수")
    p.add_argument("--limit", type=int, default=0, help="성공 회차 이만큼만 (시험용)")
    p.add_argument("--encoder-threads", type=int, default=max(4, (os.cpu_count() or 8) - 4))
    args = p.parse_args()

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    fmt = FORMATS[args.format]
    cameras = fmt["cameras"]
    rng = np.random.default_rng(args.seed)

    rows = [json.loads(line) for line in (args.src / "episodes.jsonl").read_text().splitlines() if line.strip()]
    good = [r for r in rows if r.get("success")]
    # 영상이 빠진 장이 있는 회차는 뺀다 (렌더러가 늦게 떠 shard 첫 회차 앞 장이 빈 적이 있다 — 검정 · 앞 장으로 채우면 틀린 관측을 배운다)
    depth_key = "depth_aligned" if args.format == "pick" else "depth"

    def complete(row):
        episode = args.src / "episodes" / row["episode"]
        for line in (episode / "steps.jsonl").read_text().splitlines():
            s = json.loads(line)
            if not all(s.get(k) and (episode / s[k]).exists() for k in ("rgb", depth_key)):
                return False
        return True

    whole = [r for r in good if complete(r)]
    if len(whole) < len(good):
        print(f"[to_lerobot] 영상 빠진 회차 {len(good) - len(whole)} 개 뺌", flush=True)
    good = whole
    if args.limit:
        good = good[: args.limit]
    hz = rows[0].get("hz", 10.0) if rows else 10.0
    print(f"[to_lerobot] {len(rows)} 회 중 성공 {len(good)} 회 → {args.out} ({hz:g} Hz, {args.format})", flush=True)
    if args.out.exists():
        sys.exit(f"이미 있다: {args.out} (지우고 다시)")

    features = {f"observation.images.{name}": {"dtype": "video", "shape": (h, w, 3), "names": ["height", "width", "channels"]}
                for name, (h, w) in cameras.items()}
    features["observation.state"] = {"dtype": "float32", "shape": (len(fmt["state"]),), "names": fmt["state"]}
    features["action"] = {"dtype": "float32", "shape": (len(fmt["action"]),), "names": fmt["action"]}
    dataset = LeRobotDataset.create(repo_id=args.repo_id, fps=int(round(hz)), features=features, root=args.out,
                                    robot_type="turtlebot3_waffle_pi_omx", use_videos=True,
                                    streaming_encoding=True, encoder_threads=args.encoder_threads)
    for n, row in enumerate(good, 1):
        episode = args.src / "episodes" / row["episode"]
        last = {name: None for name in cameras}
        bias = rng.normal(0.0, TARGET_BIAS_M, 3)
        for line in (episode / "steps.jsonl").read_text().splitlines():
            s = json.loads(line)
            at = lambda key: episode / s[key] if s.get(key) else None  # noqa: E731 — 없는 카메라 (pi) 는 검정
            last["realsense"] = load_rgb(at("rgb"), cameras["realsense"], last["realsense"])
            if "pi" in cameras:
                last["pi"] = load_rgb(at("pi"), cameras["pi"], last["pi"])
            depth = at("depth_aligned") if args.format == "pick" else at("depth")
            last["depth"] = load_depth(depth, cameras["depth"], last["depth"])
            frame = {f"observation.images.{name}": image for name, image in last.items()}
            frame["observation.state"] = state_vector(s, args.format, bias + rng.normal(0.0, TARGET_JITTER_M, 3))
            frame["action"] = action_vector(s, args.format)
            frame["task"] = row["instruction"]
            dataset.add_frame(frame)
        dataset.save_episode()
        if n % 50 == 0 or n == len(good):
            print(f"[to_lerobot] {n}/{len(good)}", flush=True)
    dataset.finalize()
    print(f"[to_lerobot] 끝: {dataset.num_episodes} 회 · {dataset.num_frames} 프레임", flush=True)


if __name__ == "__main__":
    main()
