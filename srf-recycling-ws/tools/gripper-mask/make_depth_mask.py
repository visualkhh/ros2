"""손목 RealSense depth 에 비친 그리퍼의 자리 (그리퍼 벌림마다) 를 재서 *_gripper_ignore_mask.json 의 "depth" 를 채운다 (실측).

카메라는 link5 에 붙어 있어 그리퍼는 화면에서 팔 자세와 상관없이 같은 화소에, 같은 깊이로 있다. 바닥은 카메라 기울기를 바꾸면 화소마다 깊이가 바뀐다.
  → 같은 벌림에서 팔 자세 둘 (카메라 기울기가 다른) 의 깊이를 비교해, 두 자세에서 값이 같은 (차 < SAME_M) 가까운 (< NEAR_M 이거나 값 없음) 화소 = 그리퍼.
  1) 자세마다 녹화 + 스윕 (make_mask.py 맨 위 1)과 같은 sweep.mjs, 팔 자세만 둘):
       srf bag record camera/depth/image_rect_raw -o A.mcap --robot <로봇> --duration 28 &
       VIZ_PORT=8080 ARM='[-0.0015,-1.0,0.299,0.726]' node tools/gripper-mask/sweep.mjs '[0,0.002,0.005,0.008,0.011,0.014,0.017,0.019]' > A.jsonl
       (B: joint4 만 1.05 로 — 카메라를 더 숙인다)
  2) ml/vla/.venv/bin/python tools/gripper-mask/make_depth_mask.py A.mcap A.jsonl B.mcap B.jsonl MASK.json [미리보기 폴더]
     MASK.json (artifacts/configs/detector/{real,sim}_realsense_gripper_ignore_mask.json) 의 각 벌림 "depth" 를 덮어쓴다 (depth 영상 0~1000 좌표) — "rgb" 는 그대로
"""
import json
import sys
import zlib

import cv2
import numpy as np
from mcap.reader import make_reader

SAME_M = 0.015   # 두 자세에서 이만큼 안으로 같으면 같은 화소
NEAR_M = 0.45    # 이보다 가까운 (또는 값 없음 0) 것만 그리퍼
MARGIN_PX = 3    # 번짐


def depth_frames(bag):
    out = []
    with open(bag, "rb") as f:
        for _, _, m in make_reader(f).iter_messages(topics=["camera/depth/image_rect_raw"]):
            out.append((m.log_time / 1e9, decode(m.data)))
    return out


def decode(data):
    """srf Image (stamp f64, frame str16, width u32, height u32, encoding str16, …) 의 16UC1 (또는 16UC1;zlib) → 미터 (h, w)"""
    o = 8 + 2 + int.from_bytes(data[8:10], "little")
    w, h = int.from_bytes(data[o:o + 4], "little"), int.from_bytes(data[o + 4:o + 8], "little")
    n = int.from_bytes(data[o + 8:o + 10], "little")
    encoding = data[o + 10:o + 10 + n].decode()
    body = o + 10 + n
    if encoding.endswith(";zlib"):  # 앞의 몇 바이트 (big-endian · step · 길이) 뒤에 zlib 덩어리 — 풀어 w*h*2 바이트가 되는 곳을 찾는다
        for skip in range(0, 24):
            try:
                raw = zlib.decompress(data[body + skip:])
            except zlib.error:
                continue
            if len(raw) >= w * h * 2:
                return np.frombuffer(raw[-w * h * 2:], "<u2").reshape(h, w) / 1000.0
        raise ValueError("depth zlib 를 못 풀었다")
    return np.frombuffer(data[-w * h * 2:], "<u2").reshape(h, w) / 1000.0


def window_median(frames, t0, t1):
    pick = [d for t, d in frames if t0 <= t <= t1]
    return np.median(np.stack(pick), axis=0) if pick else None


def gripper_polygons(a, b):
    h, w = a.shape
    near = ((a < NEAR_M) | (a == 0)) & ((b < NEAR_M) | (b == 0))
    same = np.abs(a - b) < SAME_M
    keep = (near & same).astype(np.uint8)
    k = np.ones((5, 5), np.uint8)
    keep = cv2.morphologyEx(cv2.morphologyEx(keep, cv2.MORPH_CLOSE, k, iterations=2), cv2.MORPH_OPEN, k)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(keep)
    out = np.zeros_like(keep)
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if area >= 800 and (y + bh >= h * 0.95 or x + bw >= w * 0.98 or x == 0):  # 화면 아래 · 옆에서 올라오는 것
            out[lab == i] = 1
    out = cv2.dilate(out, np.ones((2 * MARGIN_PX + 1,) * 2, np.uint8))
    contours, _ = cv2.findContours(out, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    polys = [cv2.approxPolyDP(c, 2.0, True)[:, 0] for c in contours]
    return [[[round(px / w * 1000), round(py / h * 1000)] for px, py in p] for p in polys if len(p) >= 3], out


def main():
    a_bag, a_steps, b_bag, b_steps, mask_path = sys.argv[1:6]
    preview = sys.argv[6] if len(sys.argv) > 6 else None
    fa, fb = depth_frames(a_bag), depth_frames(b_bag)
    sa = [json.loads(l) for l in open(a_steps) if l.startswith("{")]
    sb = [json.loads(l) for l in open(b_steps) if l.startswith("{")]
    mask = json.load(open(mask_path))
    result = {}
    for x, y in zip(sa, sb):
        grip = round(x["meas"], 3)
        a = window_median(fa, x["t"] - 1.5, x["t"] - 0.1)  # 단계 끝 (그리퍼가 선 뒤)
        b = window_median(fb, y["t"] - 1.5, y["t"] - 0.1)
        if a is None or b is None:
            print("프레임 없음", grip)
            continue
        polys, img = gripper_polygons(a, b)
        result[grip] = polys
        if preview:
            vis = np.clip(a / 1.0 * 255, 0, 255).astype(np.uint8)
            vis = cv2.cvtColor(vis, cv2.COLOR_GRAY2BGR)
            vis[img > 0] = (vis[img > 0] * 0.4 + np.array([255, 0, 255]) * 0.6).astype(np.uint8)
            cv2.imwrite(f"{preview}/depth_grip_{grip * 1000:04.1f}mm.png", vis)
    for m in mask["masks"]:
        near = min(result, key=lambda g: abs(g - m["grip"])) if result else None
        if near is not None:
            m["depth"] = result[near]
    mask["depth_source"] = "실측 — 팔 자세 둘 (카메라 기울기 다름) 에서 같은 값인 가까운 화소 (tools/gripper-mask/make_depth_mask.py)"
    json.dump(mask, open(mask_path, "w"), indent=1, ensure_ascii=False)
    print({g: [len(p) for p in result[g]] for g in sorted(result)})


if __name__ == "__main__":
    main()
