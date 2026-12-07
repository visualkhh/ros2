#!/usr/bin/env python3
"""사용자가 직접 찍은 코카-콜라 250ml 캔 사진 두 장(real_front.jpg 로고 면 · real_back.jpg 표시사항 면)으로
캔 몸통 둘레 텍스처 can_wrap.png (1024 x 775) 를 만든다.

  python3 -I make_can_wrap_real.py     # 이 폴더에서. Pillow · numpy 필요

- 사진을 1500x2000 으로 줄인 뒤, 행마다 캔 왼·오른 가장자리(채도 높은 화소의 직선 근사)를 잡아 그 행의 중심·반폭으로 펼친다
  (사진이 위에서 내려다본 각도라 캔이 위아래로 좁아져 보이는 것을 행마다 맞춘다). 가로 x = 중심 + sinθ · 반폭.
- 로고 면은 u=0.25, 표시사항 면은 u=0.75 (서로 마주 본다). 각 면은 정면 ±62° 만 사진에서 뽑고 ±(62~82)° 는 몸통 빨강으로 섞는다.
  두 사진이 실제로 몇 도 떨어진 면인지는 알 수 없어 마주 보게 놓았다.
- 위·아래 알루미늄 테는 자른다 (시뮬레이터가 따로 그린다). 렌더러 원통 UV: u 는 오른쪽으로 증가, v 윗쪽 = 이미지 윗줄.
shortcut: 사진에 박힌 조명 반사(세로 띠)도 그대로 들어간다, 반사 없는 사진을 구하면 바꾼다.
"""
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
W, H = 1024, 775  # 둘레 52.5π mm : 몸통 높이 125 mm = 6.2 px/mm
FRONT_LIMIT, FADE_END = np.deg2rad(62), np.deg2rad(82)


def load(name):
    return np.asarray(Image.open(HERE / name).convert("RGB").resize((1500, 2000), Image.LANCZOS)).astype(float)


def body_geometry(img, y0, y1):
    """몸통 y0..y1 행의 (왼쪽, 오른쪽) 가장자리 직선: 행 y 에서 x = a*y + b."""
    mx, mn = img.max(2), img.min(2)
    mask = ((mx - mn) / np.maximum(mx, 1) > 0.45) & (img[:, :, 0] > 100)
    ys = np.arange(y0 + 30, y1 - 30, 4)
    edges = []
    for y in ys:
        xs = np.where(mask[y - 3:y + 4].sum(0) >= 4)[0]
        xs = xs[(xs > 300) & (xs < 1250)]  # 캔은 가운데에 있다 (배경의 파란 물건 제외)
        edges.append((xs.min(), xs.max()) if len(xs) else (np.nan, np.nan))
    edges = np.array(edges, float)
    lines = []
    for col in (0, 1):
        ok = ~np.isnan(edges[:, col])
        coef = np.polyfit(ys[ok], edges[ok, col], 1)
        for _ in range(3):  # 로고 글자·반사로 어긋난 행을 빼고 다시 맞춘다
            res = np.abs(np.polyval(coef, ys[ok]) - edges[ok, col])
            keep = res < max(6.0, np.percentile(res, 70))
            coef = np.polyfit(ys[ok][keep], edges[ok, col][keep], 1)
        lines.append(coef)
    return lines


def unwrap(img, y0, y1, theta):
    """이 사진에서 둘레 각도 theta(정면 기준, 열마다) 의 몸통 H 행을 뽑는다. 반환 (H, W, 3), 빨강 기준색 (H, 3)."""
    left, right = body_geometry(img, y0, y1)
    ys = y0 + (np.arange(H) + 0.5) / H * (y1 - y0)
    l, r = np.polyval(left, ys), np.polyval(right, ys)
    mid, half = (l + r) / 2, (r - l) / 2
    x = mid[:, None] + np.sin(np.clip(theta, -FADE_END, FADE_END))[None, :] * half[:, None]
    xi = np.clip(np.floor(x).astype(int), 0, img.shape[1] - 2)
    fx = (x - xi)[:, :, None]
    yi = np.clip(np.round(ys).astype(int), 0, img.shape[0] - 1)[:, None]
    out = img[yi, xi] * (1 - fx) + img[yi, xi + 1] * fx
    # 행마다 몸통 빨강 (글자·반사를 뺀 중앙값)
    strip = img[np.round(ys).astype(int)[:, None], (mid[:, None] + np.linspace(-0.9, 0.9, 60)[None, :] * half[:, None]).astype(int)]
    mx, mn = strip.max(2), strip.min(2)
    red = (mx - mn) / np.maximum(mx, 1) > 0.6
    base = np.array([np.median(strip[i][red[i]], axis=0) if red[i].sum() > 5 else [200, 20, 20] for i in range(H)])
    base = np.array([np.median(base[max(0, i - 40):i + 41], axis=0) for i in range(H)])  # 표 줄(흰 띠)이 있는 행도 이웃 행 색으로
    return out, base


def main():
    u = (np.arange(W) + 0.5) / W
    faces = [("real_front.jpg", 0.25, 392 + 8, 1488), ("real_back.jpg", 0.75, 410 + 8, 1543)]
    result = np.zeros((H, W, 3))
    weight = np.zeros(W)
    base_all = []
    for name, center, y0, y1 in faces:
        theta = (u - center) * 2 * np.pi
        theta = (theta + np.pi) % (2 * np.pi) - np.pi
        img = load(name)
        out, base = unwrap(img, y0, y1, theta)
        w = np.clip((FADE_END - np.abs(theta)) / (FADE_END - FRONT_LIMIT), 0, 1)
        w = np.where(np.abs(theta) > FADE_END, 0, w)
        result += out * w[None, :, None]
        weight += w
        base_all.append(base)
    base = np.mean(base_all, axis=0)
    result += base[:, None, :] * np.clip(1 - weight, 0, 1)[None, :, None]
    result /= np.maximum(weight, 1)[None, :, None]
    Image.fromarray(np.clip(result, 0, 255).astype(np.uint8)).save(HERE / "can_wrap.png")


if __name__ == "__main__":
    main()
