"""RGB 마스크 다각형 (컬러 영상 0~1000) → depth 영상 좌표 (0~1000). 두 카메라는 같은 자리 · 같은 방향이라고 보고 화각 (핀홀) 만 바꾼다.
실기 depth 를 따로 재기 전의 근사 — 파일의 "depth_source" 가 "rgb 환산" 이면 실측이 아니다."""
import math


def to_depth(polys, color_hfov=69.0, depth_hfov=87.0, depth_vfov=58.0, color_aspect=0.75):
    """color_aspect = 컬러 세로/가로 (640x480 → 0.75)"""
    tc = math.tan(math.radians(color_hfov) / 2)
    ku = tc / math.tan(math.radians(depth_hfov) / 2)
    kv = tc * color_aspect / math.tan(math.radians(depth_vfov) / 2)
    out = []
    for p in polys:
        out.append([[round(500 + (u - 500) * ku), round(500 + (v - 500) * kv)] for u, v in p])
    return out
