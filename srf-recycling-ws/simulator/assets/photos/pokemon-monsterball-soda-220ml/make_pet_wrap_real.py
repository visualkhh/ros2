#!/usr/bin/env python3
"""사용자가 직접 찍은 몬스터볼 소다맛 220ml PET 사진 두 장(real_front.jpg 앞 라벨 · real_back.jpg 뒤 표시사항)으로 (라벨을 뜯은 병은 real_bare.jpg 한 장 → pet_bare_wrap.png)
5각 기둥 몸통 둘레 텍스처 pet_wrap.png (1000 x 670, 알파 포함) 를 만든다.

  python3 -I make_pet_wrap_real.py     # 이 폴더에서. Pillow · numpy 필요

몸통 높이 = 바닥 굴곡 위 ~ 어깨 아래 104 mm. 사진을 1500x2000 으로 줄여 행마다 병의 왼·오른 가장자리(손으로 잡은 직선)를 쓰고,
가로 x = 중심 + sinθ · 반폭 으로 펼친다 (원통 근사 — 렌더러의 5각 기둥은 면 5개에 u 를 고르게 나눠 입힌다).
앞 라벨은 u=0.3, 뒤 표시사항은 u=0.8 (서로 마주 본다). 각 사진은 정면 ±62° 만 쓰고 ±(62~82)° 는 가장자리 색으로 섞는다.
shortcut: 원통 근사라 면 경계에서 그림이 조금 어긋난다, 사진이 병 둘레를 다 덮지 못해 좌우 옆(±90°)은 가장자리 색이다.
"""
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

HERE = Path(__file__).resolve().parent
W, H = 1000, 670
FRONT_LIMIT, FADE_END = np.deg2rad(62), np.deg2rad(82)

# (사진, u 중심, 몸통 위 y, 아래 y, 왼쪽 가장자리 (x@y 두 점), 오른쪽 가장자리)
FACES = [
    ("real_front.jpg", 0.3, 577, 1371, ((531, 700), (540, 1371)), ((935, 700), (905, 1371))),
    ("real_back.jpg", 0.8, 541, 1311, ((422, 700), (440, 1311)), ((800, 700), (780, 1311))),
]


def line(p0, p1):
    (x0, y0), (x1, y1) = p0, p1
    return lambda y: x0 + (x1 - x0) * (y - y0) / (y1 - y0)


def unwrap(name, y0, y1, left, right, theta):
    img = Image.open(HERE / name).convert("RGB").resize((1500, 2000), Image.LANCZOS)
    a = np.asarray(img).astype(float)
    ys = y0 + (np.arange(H) + 0.5) / H * (y1 - y0)
    l, r = line(*left)(ys), line(*right)(ys)
    mid, half = (l + r) / 2, (r - l) / 2
    yi = np.round(ys).astype(int)[:, None]

    def sample(th):
        x = mid[:, None] + np.sin(th) * half[:, None]
        xi = np.clip(np.floor(x).astype(int), 0, 1498)
        fx = (x - xi)[:, :, None]
        return a[yi, xi] * (1 - fx) + a[yi, xi + 1] * fx

    out = sample(np.clip(theta, -FADE_END, FADE_END)[None, :])
    # 가장자리 색: 정면 ±(50~62)° 구간의 행별 평균 (좌우 평균)
    band = np.deg2rad(np.linspace(50, 62, 8))
    edge = np.mean([sample(np.full((1, 1), t)) for t in list(band) + list(-band)], axis=0)[:, 0, :]
    edge = np.array(Image.fromarray(edge[:, None, :].astype(np.uint8)).filter(ImageFilter.GaussianBlur(6)))[:, 0, :].astype(float)
    return out, edge


# 라벨을 뜯은 병 (사진 한 장, 앞면만)
BARE_FACES = [("real_bare.jpg", 0.3, 710, 1650, ((520, 700), (520, 1650)), ((955, 700), (955, 1650)))]


def build(faces, out_name, alpha_clear, alpha_photo):
    u = (np.arange(W) + 0.5) / W
    result, weight, edges = np.zeros((H, W, 3)), np.zeros(W), []
    for name, center, y0, y1, left, right in faces:
        theta = (u - center) * 2 * np.pi
        theta = (theta + np.pi) % (2 * np.pi) - np.pi
        out, edge = unwrap(name, y0, y1, left, right, theta)
        w = np.where(np.abs(theta) > FADE_END, 0, np.clip((FADE_END - np.abs(theta)) / (FADE_END - FRONT_LIMIT), 0, 1))
        result += out * w[None, :, None]
        weight += w
        edges.append(edge)
    result += np.mean(edges, axis=0)[:, None, :] * np.clip(1 - weight, 0, 1)[None, :, None]
    result /= np.maximum(weight, 1)[None, :, None]
    # 알파: 사진이 덮은 곳(라벨)은 거의 불투명, 사진이 못 덮은 옆면은 투명 PET (뒤가 비친다)
    alpha = (alpha_clear + (alpha_photo - alpha_clear) * np.clip(weight, 0, 1)) * 255
    rgba = np.dstack([np.clip(result, 0, 255), np.broadcast_to(alpha[None, :], (H, W))]).astype(np.uint8)
    Image.fromarray(rgba, "RGBA").save(HERE / out_name)


def main():
    build(FACES, "pet_wrap.png", 0.24, 0.94)
    build(BARE_FACES, "pet_bare_wrap.png", 0.28, 0.45)


if __name__ == "__main__":
    main()
