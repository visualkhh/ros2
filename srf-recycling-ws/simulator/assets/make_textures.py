#!/usr/bin/env python3
"""직접 찍은 사진(photos/<폴더>/orig*.jpg) → 시뮬레이터 텍스처(photos/<폴더>/<이름>.png).

  tools/.venv/bin/python simulator/assets/make_textures.py

자르는 영역은 사진 크기에 대한 비율 (x0, y0, x1, y1). 사진을 새로 찍으면 비율만 고치면 된다.
원통(캔)·5각 기둥(페트)은 정면 사진의 가로를 각도로 펴서(asin) 앞·뒤 두 장을 이어 한 바퀴로 만든다.
"""
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageOps

ROOT = Path(__file__).resolve().parent / "photos"


def load(path):
    return ImageOps.exif_transpose(Image.open(ROOT / path)).convert("RGB")


def crop(path, box):
    im = load(path)
    w, h = im.size
    return im.crop((int(box[0] * w), int(box[1] * h), int(box[2] * w), int(box[3] * h)))


def unwrap(im, width, height, spread=0.85):
    """원통 정면 사진 → 반 바퀴 펼친 그림. spread: 양쪽 가장자리(번쩍임·찌그러짐)를 뺀 각도 비율"""
    a = np.asarray(im.resize((im.width, height), Image.BICUBIC))
    out = np.zeros((height, width, 3), dtype=np.uint8)
    for u in range(width):
        theta = (u / (width - 1) - 0.5) * math.pi * spread
        x = (math.sin(theta) / 2 + 0.5) * (im.width - 1)
        out[:, u] = a[:, int(round(x))]
    return Image.fromarray(out)


def wrap(front, back, size=(1024, 512)):
    half = size[0] // 2
    out = Image.new("RGB", size)
    out.paste(unwrap(front, half, size[1]), (0, 0))
    out.paste(unwrap(back, half, size[1]), (half, 0))
    return out


def clear_alpha(im, floor=70):
    """투명 페트: 뒤 흰 종이가 비친 밝고 무채색인 곳은 반투명, 라벨(색·글씨)은 불투명"""
    a = np.asarray(im).astype(np.float32) / 255.0
    sat = a.max(axis=2) - a.min(axis=2)
    bright = a.mean(axis=2)
    opaque = np.clip((sat - 0.08) / 0.15, 0, 1)
    opaque = np.maximum(opaque, np.clip((0.55 - bright) / 0.25, 0, 1))  # 진한 글씨
    alpha = (floor + (255 - floor) * opaque).astype(np.uint8)
    return Image.fromarray(np.dstack([np.asarray(im), alpha]), "RGBA")


def save(im, path, size=None):
    if size:
        im = im.resize(size, Image.BICUBIC)
    im.save(ROOT / path)
    print("→", path, im.size)


def main():
    # 코카-콜라 250ml 캔: 위·아래 알루미늄 테를 뺀 몸통
    save(wrap(crop("coca-cola-250ml/orig_front.jpg", (0.375, 0.20, 0.645, 0.715)),
              crop("coca-cola-250ml/orig_back.jpg", (0.335, 0.20, 0.600, 0.745))), "coca-cola-250ml/can_wrap.png")
    # 포켓몬 몬스터볼 소다 220ml: 어깨 아래 몸통 (장난감 마개는 시뮬레이터에 없다)
    pet = wrap(crop("pokemon-monsterball-soda-220ml/orig_front.jpg", (0.365, 0.30, 0.600, 0.700)),
               crop("pokemon-monsterball-soda-220ml/orig_back.jpg", (0.355, 0.30, 0.590, 0.690)))
    save(clear_alpha(pet), "pokemon-monsterball-soda-220ml/pet_wrap.png")
    bare = crop("pokemon-monsterball-soda-220ml/orig_bare.jpg", (0.345, 0.36, 0.615, 0.820))
    save(clear_alpha(wrap(bare, bare), floor=45), "pokemon-monsterball-soda-220ml/pet_bare_wrap.png")
    # 남양 에몽 190ml: 앞면 · 옆면 (뒷면 사진은 없어 앞면을, 왼쪽은 오른쪽 옆면을 쓴다)
    for folder, front, side in (
        ("namyang-chocoemong-190ml", (0.355, 0.185, 0.615, 0.640), (0.325, 0.245, 0.550, 0.705)),
        ("namyang-malchaemong-190ml", (0.355, 0.200, 0.625, 0.760), (0.345, 0.235, 0.570, 0.765)),
    ):
        f = crop(f"{folder}/orig_front.jpg", front)
        s = crop(f"{folder}/orig_side.jpg", side)
        save(f, f"{folder}/front.png", (250, 550))
        save(f, f"{folder}/back.png", (250, 550))
        save(s, f"{folder}/right.png", (185, 550))
        save(s, f"{folder}/left.png", (185, 550))
    # 바닥 카펫 (반복 무늬): 가운데 정사각
    save(crop("carpet-floor/orig.jpg", (0.10, 0.25, 0.90, 0.85)), "carpet-floor/floor.png", (512, 512))
    # 아크릴 벽 패널
    save(crop("acrylic-wall/orig.jpg", (0.02, 0.33, 0.91, 0.78)), "acrylic-wall/wall.png", (1024, 512))
    # 골판지 장애물: 큰 면 · 옆면 · 무늬 없는 면
    save(crop("cardboard-obstacle/orig_big.jpg", (0.01, 0.33, 0.95, 0.94)), "cardboard-obstacle/big.png", (1024, 660))
    save(crop("cardboard-obstacle/orig_side.jpg", (0.22, 0.04, 0.65, 0.95)), "cardboard-obstacle/side.png", (300, 640))
    save(crop("cardboard-obstacle/orig_big.jpg", (0.10, 0.40, 0.60, 0.80)), "cardboard-obstacle/plain.png", (256, 256))


if __name__ == "__main__":
    main()
