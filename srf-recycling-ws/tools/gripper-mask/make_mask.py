"""손목 RealSense 에 비친 그리퍼의 자리 (그리퍼 벌림마다) → 엔진 검출 무시 영역 JSON. 실기 · 시뮬레이터 같은 방법.

손목 카메라는 link5 에 붙어 있어 화면 속 그리퍼는 그리퍼 벌림 하나로만 바뀐다 — 한 번 재 둔다.
  1) 녹화를 켜고 (srf bag record camera/color/image_raw -o sweep.mcap --robot <로봇> --duration 32)
     팔을 앞으로 (바닥이 보이게) 두고 그리퍼를 단계마다 2.5 s 씩 세우며 제자리에서 돌린다 (viz 경유):
       VIZ_PORT=8080 SPIN=0.6 ARM='[-0.0015,-1.0,0.299,0.726]' node tools/gripper-mask/sweep.mjs '[0,0.002,0.005,0.008,0.011,0.014,0.017,0.019]' > steps.jsonl
  2) ml/vla/.venv/bin/python tools/gripper-mask/make_mask.py sweep.mcap steps.jsonl OUT.json [미리보기 폴더] --still
     실기 → artifacts/configs/detector/real_realsense_gripper_ignore_mask.json · 시뮬레이터 → artifacts/configs/detector/sim_realsense_gripper_ignore_mask.json
--still: 돌리는 동안 배경은 바뀌고 그리퍼는 그대로 — 밝기 폭이 작은 픽셀 덩어리 중 화면 아래 · 오른쪽 끝에 닿은 것을
윤곽선 그대로 (손가락 사이 틈은 비운다), 번짐만큼 넓혀 낸다. (--still 없이: 어두운 무채색 — 실기 검정 그리퍼 첫 측정 2026-12-09)
"""
import io
import json
import sys

import cv2
from depth_mask import to_depth
import numpy as np
from mcap.reader import make_reader

STILL_SPREAD = 32  # 돌리는 동안 밝기 폭 (0~255) 이 이보다 작으면 그리퍼 — 시뮬 음영 ±20, 배경은 60 넘게 바뀐다
MARGIN_PX = 3  # 640 x 360 기준 — 흔들림 번짐 (8 이면 그리퍼 둘레 바닥까지 넓게 덮었다, 사용자 2026-12-09: "더 촘촘하게")


def frames(bag):
    out = []
    with open(bag, "rb") as f:
        for _, _, m in make_reader(f).iter_messages(topics=["camera/color/image_raw"]):
            out.append((m.log_time / 1e9, m.data))
    return out


def decode(data):
    """srf Image (stamp f64, frame str16, width u32, height u32, encoding str16, …, 끝에 픽셀) → BGR. 실기 jpeg · 시뮬 rgb8"""
    o = 8 + 2 + int.from_bytes(data[8:10], "little")
    w, h = int.from_bytes(data[o:o + 4], "little"), int.from_bytes(data[o + 4:o + 8], "little")
    n = int.from_bytes(data[o + 8:o + 10], "little")
    encoding = data[o + 10:o + 10 + n].decode()
    if encoding == "jpeg":
        return cv2.imdecode(np.frombuffer(data[data.find(b"\xff\xd8\xff"):], np.uint8), cv2.IMREAD_COLOR)
    pixels = np.frombuffer(data[-w * h * 3:], np.uint8).reshape(h, w, 3)
    return pixels if encoding == "bgr8" else cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)


def gripper_polygons(image, still=None):
    """still: 로봇을 돌리는 동안 거의 안 변한 픽셀 (시뮬레이터 — 그리퍼가 밝은 회색이라 어둡기로 못 가른다). 없으면 어두운 무채색 (실기 검정 그리퍼)"""
    h, w = image.shape[:2]
    v = image.max(axis=2).astype(int)
    dark = still.astype(np.uint8) if still is not None else ((v < 95) & (v - image.min(axis=2) < 40)).astype(np.uint8)
    k = np.ones((5, 5), np.uint8)
    dark = cv2.morphologyEx(cv2.morphologyEx(dark, cv2.MORPH_CLOSE, k, iterations=2), cv2.MORPH_OPEN, k)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(dark)
    keep = np.zeros_like(dark)
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if area >= 800 and y > h * 0.15 and (y + bh >= h * 0.95 or x + bw >= w * 0.98):  # 위에서 내려오는 벽 · 하늘은 아니다
            keep[lab == i] = 1
    keep = cv2.dilate(keep, np.ones((2 * MARGIN_PX + 1,) * 2, np.uint8))
    contours, _ = cv2.findContours(keep, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    polys = [cv2.approxPolyDP(c, 2.0, True)[:, 0] for c in contours]
    return [[[round(px / w * 1000), round(py / h * 1000)] for px, py in p] for p in polys if len(p) >= 3]


def main():
    args = [a for a in sys.argv[1:] if a != "--still"]
    still_mode = "--still" in sys.argv
    bag, steps_path, out_path = args[:3]
    preview = args[3] if len(args) > 3 else None
    steps = [json.loads(line) for line in open(steps_path) if line.startswith("{")]
    all_frames = frames(bag)
    masks = {}
    for st in steps:
        grip = round(st["meas"], 3)
        if grip in masks:
            continue
        t, data = min(all_frames, key=lambda f: abs(f[0] - (st["t"] - 0.3)))  # 단계 끝 (멈춘 뒤)
        image = decode(data)
        still = None
        if still_mode:  # 단계 동안 (그리퍼가 선 뒤) 픽셀 밝기 폭이 작은 곳
            window = [decode(d).max(axis=2).astype(np.int16) for ft, d in all_frames if st["t"] - 2.0 <= ft <= st["t"] - 0.1]
            spread = np.clip(np.max(window, axis=0) - np.min(window, axis=0), 0, 255).astype(np.uint8)
            still = spread < STILL_SPREAD
        masks[grip] = gripper_polygons(image, still)
        if preview:
            h, w = image.shape[:2]
            for p in masks[grip]:
                cv2.polylines(image, [np.array([[x * w / 1000, y * h / 1000] for x, y in p], np.int32)], True, (255, 0, 255), 2)
            cv2.imwrite(f"{preview}/grip_{grip * 1000:04.1f}mm.png", image)
    json.dump({"camera": "realsense", "grip_joint": "gripper_left_joint", "image": "0~1000 (rgb: 컬러 영상, depth: depth 영상 — 둘 다 bbox 와 같은 비율 좌표)",
               "depth_source": "rgb 환산 (화각만 바꾼 근사, 실측 아님) — 실측은 make_depth_mask.py",
               "masks": [{"grip": g, "rgb": masks[g], "depth": to_depth(masks[g])} for g in sorted(masks)]}, open(out_path, "w"), indent=1)
    print({g: [len(p) for p in masks[g]] for g in sorted(masks)})


if __name__ == "__main__":
    main()
