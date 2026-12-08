#!/usr/bin/env python3
"""시뮬 시범 (srf_recycling_ws_vla_demos 출력) → LeRobot 데이터셋 (SmolVLA 학습용).

    ml/vla/.venv/bin/python ml/vla/to_lerobot.py artifacts/datasets/vla/v10 --out artifacts/datasets/vla/v10-lerobot

- 성공한 회차만 쓴다 (선생이 실패한 행동은 배우면 안 된다)
- 카메라 3개: realsense (640x360 RGB), pi (400x300 RGB), depth (424x240 → 가까울수록 밝은 3채널, 0 = 값 없음)
- state 13: 관절 4 + 그리퍼 위치 · 관절 전류 4 + 그리퍼 전류 · odom v · w · 앞 라이다 최소 거리
- action 8: v · w · joint1~4 · gripper · done (1 = 이 스텝에서 끝)
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np
from PIL import Image

STATE_NAMES = ["j1", "j2", "j3", "j4", "grip", "cur_j1", "cur_j2", "cur_j3", "cur_j4", "cur_grip", "odom_v", "odom_w", "front_m"]
ACTION_NAMES = ["v", "w", "j1", "j2", "j3", "j4", "grip", "done"]
CAMERAS = {"realsense": (360, 640), "pi": (300, 400), "depth": (240, 424)}
DEPTH_FAR_MM = 2000.0


def state_vector(s):
    arm = s["state"]["arm"]
    return np.asarray(arm["position"][:5] + arm["current"][:5] +
                      [s["state"]["odom"]["v"], s["state"]["odom"]["w"], min(3.0, s["state"]["scan_front_min"] or 3.0)],
                      dtype=np.float32)


def action_vector(s):
    a = s["action"]
    return np.asarray([a["v"], a["w"], *a["joints"], a["gripper"], 1.0 if a.get("done") else 0.0], dtype=np.float32)


def load_rgb(path, shape, last):
    if path.exists():
        image = np.asarray(Image.open(path).convert("RGB"))
        if image.shape[:2] == shape:
            return image
    return last if last is not None else np.zeros((*shape, 3), np.uint8)  # 첫 프레임 전이면 검정, 빠지면 앞 프레임


def load_depth(path, shape, last):
    if not path.exists():
        return last if last is not None else np.zeros((*shape, 3), np.uint8)
    d = np.asarray(Image.open(path)).astype(np.float32)
    v = np.where(d > 0, np.clip(1.0 - d / DEPTH_FAR_MM, 0.0, 1.0) * 255.0, 0.0).astype(np.uint8)
    return np.repeat(v[..., None], 3, axis=2)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("src", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--repo-id", default="local/srf_pick")
    p.add_argument("--limit", type=int, default=0, help="성공 회차 이만큼만 (시험용)")
    p.add_argument("--encoder-threads", type=int, default=max(4, (os.cpu_count() or 8) - 4))
    args = p.parse_args()

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    rows = [json.loads(line) for line in (args.src / "episodes.jsonl").read_text().splitlines() if line.strip()]
    good = [r for r in rows if r.get("success")]
    if args.limit:
        good = good[: args.limit]
    hz = rows[0].get("hz", 10.0) if rows else 10.0
    print(f"[to_lerobot] {len(rows)} 회 중 성공 {len(good)} 회 → {args.out} ({hz:g} Hz)", flush=True)
    if args.out.exists():
        sys.exit(f"이미 있다: {args.out} (지우고 다시)")

    features = {f"observation.images.{name}": {"dtype": "video", "shape": (h, w, 3), "names": ["height", "width", "channels"]}
                for name, (h, w) in CAMERAS.items()}
    features["observation.state"] = {"dtype": "float32", "shape": (len(STATE_NAMES),), "names": STATE_NAMES}
    features["action"] = {"dtype": "float32", "shape": (len(ACTION_NAMES),), "names": ACTION_NAMES}
    dataset = LeRobotDataset.create(repo_id=args.repo_id, fps=int(round(hz)), features=features, root=args.out,
                                    robot_type="turtlebot3_waffle_pi_omx", use_videos=True,
                                    streaming_encoding=True, encoder_threads=args.encoder_threads)
    for n, row in enumerate(good, 1):
        episode = args.src / "episodes" / row["episode"]
        last = {name: None for name in CAMERAS}
        for line in (episode / "steps.jsonl").read_text().splitlines():
            s = json.loads(line)
            last["realsense"] = load_rgb(episode / s["rgb"], CAMERAS["realsense"], last["realsense"])
            last["pi"] = load_rgb(episode / s["pi"], CAMERAS["pi"], last["pi"])
            last["depth"] = load_depth(episode / s["depth"], CAMERAS["depth"], last["depth"])
            frame = {f"observation.images.{name}": image for name, image in last.items()}
            frame["observation.state"] = state_vector(s)
            frame["action"] = action_vector(s)
            frame["task"] = row["instruction"]
            dataset.add_frame(frame)
        dataset.save_episode()
        if n % 50 == 0 or n == len(good):
            print(f"[to_lerobot] {n}/{len(good)}", flush=True)
    dataset.finalize()
    print(f"[to_lerobot] 끝: {dataset.num_episodes} 회 · {dataset.num_frames} 프레임", flush=True)


if __name__ == "__main__":
    main()
