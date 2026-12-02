#!/usr/bin/env python3
"""프로젝트 3: 순정 Waffle Pi 카메라 브라켓을 뒤집어 3층 윗면에 단 모양의 메시를 만든다.

입력  turtlebot3_waffle_pi/base.stl        (순정: 브라켓이 3층 아래에 발을 두고 판이 위로 솟아 있다)
출력  turtlebot3_waffle_pi/base_project3.stl   브라켓·카메라·나사를 뺀 차체
      mount/project3_pi_bracket.stl            뒤집은 브라켓 + 카메라 (base 와 같은 좌표계)

  python3 make_project3_pi_bracket.py            # 이 폴더에서. numpy · scipy 필요

변환 (base.stl 좌표, mm — 3층 윗면 z=91.5, 아랫면 z=87.0):
  브라켓(#377)      x축으로 180° 회전: (y, z) -> (-y, 174 - z)   발 아랫면(82.5)이 3층 윗면(91.5)에 오고, 판은 아래로 늘어진다
  카메라 기판·렌즈  뒤집지 않는다. 윗구멍 2개(z=105.6)를 뒤집힌 브라켓의 맨 아래 구멍 쌍(z=68.4)에 맞춘다: z -= 37.2
  나사              카메라 윗구멍 쪽 2개는 카메라와 같이 옮기고, 안 쓰는 아랫구멍 쪽 2개와 3층을 관통하던 긴 나사 4개는 뺀다
결과: 렌즈 중심 z = 93.0 - 37.2 = 55.8 mm (2층 윗면 46.5 보다 조금 위), 기판 z 46.5~70.4.
"""
import struct
import sys
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

HERE = Path(__file__).resolve().parent
SRC = HERE / "turtlebot3_waffle_pi" / "base.stl"
OUT_BASE = HERE / "turtlebot3_waffle_pi" / "base_project3.stl"
OUT_BRACKET = HERE / "mount" / "project3_pi_bracket.stl"
X_OFFSET = -64.0  # URDF base_link visual 의 x 오프셋 (mm). 메시 좌표 -> base_link 좌표 (구분용, 변환은 메시 좌표에서 한다)

FLIP = [377]  # 브라켓
CAMERA = [407, 418, 419, 409, 411, 413, 415, 417, 421]  # 기판 · 렌즈 · 윗구멍 쪽 나사
DROP = [408, 410, 412, 414, 416, 420, 380, 381, 387, 388]  # 아랫구멍 쪽 나사 · 3층을 관통하던 긴 나사
FLIP_Z = 174.0  # = 3층 윗면 91.5 + 브라켓 발 윗면 82.5
CAMERA_DZ = -37.2


def read_stl(path):
    data = path.read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    arr = np.frombuffer(data[84:], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), count=n)
    return arr["v"].reshape(-1, 3, 3).astype(np.float64)


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float64)
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    length = np.linalg.norm(normal, axis=1, keepdims=True)
    normal = np.divide(normal, length, out=np.zeros_like(normal), where=length > 1e-12)
    out = np.zeros(len(tris), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    out["n"] = normal
    out["v"] = tris.reshape(-1, 9)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"project3 pi camera bracket".ljust(80, b" ") + struct.pack("<I", len(tris)) + out.tobytes())


def components(tris):
    flat = tris.reshape(-1, 3)
    unique, inverse = np.unique(np.round(flat * 1000).astype(np.int64), axis=0, return_inverse=True)
    tri = inverse.reshape(-1, 3)
    rows = np.concatenate([tri[:, 0], tri[:, 1]])
    cols = np.concatenate([tri[:, 1], tri[:, 2]])
    graph = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(len(unique), len(unique)))
    _, label = connected_components(graph, directed=False)
    return label[tri[:, 0]]


def main():
    tris = read_stl(SRC)
    label = components(tris)
    # 구성 요소 번호가 기대한 부품인지 검사한다 (메시가 바뀌었으면 여기서 멈춘다)
    bracket = tris[np.isin(label, FLIP)]
    board = tris[np.isin(label, [407])]
    assert abs(bracket[:, :, 2].min() - 79.3) < 0.2 and abs(bracket[:, :, 2].max() - 108.8) < 0.2, "#377 이 브라켓이 아니다"
    assert abs(board[:, :, 2].min() - 83.7) < 0.2 and abs(board[:, :, 2].max() - 107.6) < 0.2, "#407 이 카메라 기판이 아니다"

    flipped = bracket.copy()
    flipped[:, :, 1] *= -1
    flipped[:, :, 2] = FLIP_Z - flipped[:, :, 2]
    # 회전이라 감는 방향이 유지된다 (거울 반사가 아니다)
    moved = tris[np.isin(label, CAMERA)].copy()
    moved[:, :, 2] += CAMERA_DZ
    keep = ~np.isin(label, FLIP + CAMERA + DROP)
    write_stl(OUT_BASE, tris[keep])
    write_stl(OUT_BRACKET, np.concatenate([flipped, moved]))
    lens_z = 93.0 + CAMERA_DZ
    print(f"base_project3.stl  {int(keep.sum())} tris (원본 {len(tris)})")
    print(f"project3_pi_bracket.stl  {len(flipped) + len(moved)} tris  브라켓 z {flipped[:, :, 2].min():.1f}~{flipped[:, :, 2].max():.1f}, 기판 z {board[:, :, 2].min() + CAMERA_DZ:.1f}~{board[:, :, 2].max() + CAMERA_DZ:.1f}, 렌즈 z {lens_z:.1f} mm")


if __name__ == "__main__":
    sys.exit(main())
