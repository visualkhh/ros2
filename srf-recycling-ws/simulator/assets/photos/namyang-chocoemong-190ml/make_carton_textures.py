#!/usr/bin/env python3
"""남양 초코에몽 190ml 카톤 사진으로 시뮬레이터 우유팩의 면별 텍스처를 만든다.

  python3 make_carton_textures.py [폴더]   # 폴더(기본: 이 스크립트가 있는 폴더)의 photo_3q.jpg · label_flat.jpg 로 만든다.
                                           # Pillow · numpy · opencv-python 필요. 말차에몽: python3 ../namyang-chocoemong-190ml/make_carton_textures.py .

입력  photo_3q.jpg     사선(3/4)에서 본 제품 사진 (640x640) — 앞면·옆면을 원근 보정해서 편다
      label_flat.jpg   상세 페이지의 표시사항(로고·영양정보) 평면 그림 — 뒷면
출력  front.png right.png back.png left.png   (바깥에서 볼 때의 그림, 렌더러 박스 UV 규약: 왼쪽 아래 (0,1), 윗줄 = 위)
치수  사용자 실측: 앞·뒤 50 mm, 옆 37 mm, 몸통 높이 110 mm (전체 118 mm = 몸통 + 윗면 3 + 핀 5) 가 5000 화소/m 이 되게
모서리 좌표는 사진의 눈금 확대본에서 읽은 값이다 (몇 화소 오차). 초코에몽·말차에몽 사진은 윤곽이 화소 단위로 같아(같은 촬영 구도) 같은 좌표를 쓴다.
"""
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
PX_PER_M = 5000
W, D, H = 0.050, 0.037, 0.110  # 앞폭 · 옆폭(깊이) · 몸통 높이 (m) — 사용자 실측
FRONT_QUAD = [(243, 148), (369, 160), (369, 540), (243, 522)]   # 왼위 · 오른위 · 오른아래 · 왼아래 (사진 화소)
SIDE_QUAD = [(373, 215), (404, 207), (404, 506), (373, 514)]    # 오른쪽 옆면 가운데 (리본 글씨 쪽): 위 모서리의 지붕 핀 부분은 뺀다


def warp(photo, quad, size):
    w, h = size
    src = np.float32(quad)
    dst = np.float32([(0, 0), (w - 1, 0), (w - 1, h - 1), (0, h - 1)])
    matrix = cv2.getPerspectiveTransform(src, dst)
    return cv2.warpPerspective(photo, matrix, (w, h), flags=cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)


def main():
    out = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else HERE
    photo = np.asarray(Image.open(out / "photo_3q.jpg").convert("RGB"))
    fw, fh, sw = round(W * PX_PER_M), round(H * PX_PER_M), round(D * PX_PER_M)
    front = warp(photo, FRONT_QUAD, (fw, fh))
    right = warp(photo, SIDE_QUAD, (sw, fh))
    left = right[:, ::-1].copy()  # 반대쪽 옆면도 같은 인쇄 (바깥에서 보면 좌우가 뒤집힌다)
    # 뒷면: 앞면 아래쪽 노랑을 바탕으로, 표시사항 평면 그림을 가운데 위쪽에 붙인다
    yellow = np.median(front[int(fh * 0.25):int(fh * 0.4), 8:fw // 6].reshape(-1, 3), axis=0)
    back = np.empty_like(front)
    back[:] = yellow.astype(np.uint8)
    label = Image.open(out / "label_flat.jpg").convert("RGB")
    scale = (fw * 0.9) / label.width
    label = label.resize((round(label.width * scale), round(label.height * scale)), Image.LANCZOS)
    canvas = Image.fromarray(back)
    canvas.paste(label, ((fw - label.width) // 2, int(fh * 0.06)))
    for name, image in (("front", front), ("right", right), ("back", np.asarray(canvas)), ("left", left)):
        Image.fromarray(image).save(out / f"{name}.png")
    print(f"front {fw}x{fh}, side {sw}x{fh}, back {fw}x{fh}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
