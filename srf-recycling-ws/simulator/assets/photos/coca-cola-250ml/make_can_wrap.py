#!/usr/bin/env python3
"""코카-콜라 250ml 캔 제품 사진(front.jpg)을 시뮬레이터 캔 몸통의 둘레 텍스처(can_wrap.png)로 펼친다.

  python3 make_can_wrap.py          # 이 폴더에서. Pillow · numpy 필요

사진은 원통을 정면에서 본 그림이라 가로 x 는 sin(θ) 에 비례한다 (정사영). 둘레 한 바퀴로 펼치려면 θ = asin(x) 로 다시 뽑는다.
  - 정면 ±62° 는 사진에서 뽑고, 그 바깥 ±(62~78)° 는 몸통 색으로 서서히 섞는다 (가장자리는 화소가 늘어져 번진다).
  - 실제 캔처럼 로고가 마주 보는 두 면(u=0.25, 0.75)에 온다. 렌더러 원통 UV 규약: u = 각도/2π (바깥에서 보면 오른쪽으로 증가), v 위쪽 = 이미지 윗줄.
출력 규격: 1024 x H (H = 몸통 가로선 개수), 위·아래 알루미늄 테는 사진에서 잘라 낸다 (시뮬레이터가 따로 그린다).
"""
import sys
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
W = 1024
FRONT_LIMIT = np.deg2rad(62)  # 이 안쪽은 사진 그대로 (더 바깥은 화소가 1/cosθ 배 늘어져 번진다)
FADE_END = np.deg2rad(78)     # 여기까지 몸통 색으로 섞는다


def main():
    img = np.asarray(Image.open(HERE / "front.jpg").convert("RGB")).astype(np.float64)
    h, w, _ = img.shape
    mx, mn = img.max(2), img.min(2)
    sat = (mx - mn) / np.maximum(mx, 1)
    nonwhite = mn < 225
    cols = np.where(nonwhite.any(0))[0]
    c0, c1 = cols.min() + 3, cols.max() - 3          # 가장자리 안티앨리어싱을 안쪽으로 피한다
    rows_any = np.where(nonwhite[:, (c0 + c1) // 2])[0]
    top, bottom = rows_any.min(), rows_any.max()
    # 몸통 = 빨강(채도 높음) 구간. 가장자리 열(로고 없는 곳)로 위·아래 알루미늄 테의 경계를 찾는다
    edge = c0 + 6
    red = (sat[:, edge] > 0.55) & (img[:, edge, 0] > 150)
    red_rows = np.where(red)[0]
    r0, r1 = red_rows.min(), red_rows.max()
    body = img[r0:r1 + 1, c0:c1 + 1]
    bh, bw, _ = body.shape
    half, mid = (bw - 1) / 2.0, (bw - 1) / 2.0

    u = (np.arange(W) + 0.5) / W
    # 가장 가까운 로고 중심(0.25 또는 0.75) 기준 각도
    theta = ((u - 0.25 + 0.25) % 0.5 - 0.25) * 2 * np.pi
    x = mid + np.sin(theta) * half
    x0 = np.clip(np.floor(x).astype(int), 0, bw - 2)
    fx = (x - x0)[None, :, None]
    sampled = body[:, x0] * (1 - fx) + body[:, x0 + 1] * fx
    # 몸통 색: 행마다 빨강(채도 높은) 화소의 중앙값 — 로고 글자(흰색)가 섞이지 않게 (위아래 그라데이션은 유지)
    body_sat = sat[r0:r1 + 1, c0:c1 + 1]
    base = np.empty((bh, 1, 3))
    for row in range(bh):
        mask = body_sat[row] > 0.6
        base[row, 0] = np.median(body[row][mask], axis=0) if mask.sum() > 10 else np.median(body[row], axis=0)
    t = np.clip((np.abs(theta) - FRONT_LIMIT) / (FADE_END - FRONT_LIMIT), 0, 1)
    t = (t * t * (3 - 2 * t))[None, :, None]
    out = sampled * (1 - t) + base * t
    Image.fromarray(np.clip(out, 0, 255).astype(np.uint8)).save(HERE / "can_wrap.png")

    total = bottom - top + 1
    print(f"사진 {w}x{h}  캔 폭 {c1 - c0 + 1}px  전체 높이 {total}px  (높이/폭 = {total / (c1 - c0 + 7):.3f})")
    print(f"몸통(빨강) 행 {r0}~{r1} = {bh}px, 위 테 {r0 - top}px · 아래 테 {bottom - r1}px  -> can_wrap.png {W}x{bh}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
