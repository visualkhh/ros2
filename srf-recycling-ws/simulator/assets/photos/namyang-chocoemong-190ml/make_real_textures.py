#!/usr/bin/env python3
"""사용자가 직접 찍은 초코에몽 190ml 사진(real_front.jpg 넓은 면 · real_side.jpg 좁은 면)에서 면 텍스처를 만든다.

  python3 -I make_real_textures.py     # 이 폴더에서. Pillow · numpy 필요

사진은 위에서 살짝 내려다본 각도라 면이 사다리꼴이다. 몸통 구간(높이 110 mm: 맨 위 지붕 접합부 윗쪽 8 mm 는 뺀다)의
네 모서리를 잡아 원근 변환으로 펴서 front.png (250x550) · right.png / left.png (185x550) 로 쓴다 (5 px/mm).
뒷면 back.png 는 이 사진에 없어 카탈로그 사진(make_carton_textures.py)에서 만든 것을 그대로 둔다.
shortcut: 좁은 면은 한 장뿐이라 left 도 같은 그림 (반대쪽 좁은 면 사진을 받으면 따로 만든다).
"""
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent

# (좌상, 우상, 우하, 좌하) 사진 속 몸통 모서리
FRONT = [(511, 430), (913, 430), (884, 1282), (531, 1282)]
SIDE = [(488, 519), (820, 519), (807, 1466), (527, 1466)]


def warp(src, quad, size):
    w, h = size
    out = [(0, 0), (w, 0), (w, h), (0, h)]
    a = []
    for (x, y), (u, v) in zip(out, quad):
        a.append([x, y, 1, 0, 0, 0, -u * x, -u * y])
        a.append([0, 0, 0, x, y, 1, -v * x, -v * y])
    b = [c for p in quad for c in p]
    coeffs = np.linalg.solve(np.array(a, float), np.array(b, float))
    return src.transform(size, Image.PERSPECTIVE, tuple(coeffs), Image.BICUBIC)


def main():
    front = warp(Image.open(HERE / "real_front.jpg").convert("RGB").resize((1500, 2000), Image.LANCZOS), FRONT, (250, 550))
    side = warp(Image.open(HERE / "real_side.jpg").convert("RGB").resize((1500, 2000), Image.LANCZOS), SIDE, (185, 550))
    front.save(HERE / "front.png")
    side.save(HERE / "right.png")
    side.save(HERE / "left.png")


if __name__ == "__main__":
    main()
