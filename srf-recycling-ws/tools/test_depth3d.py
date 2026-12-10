"""depth3d.py 확인 (align_depth.hpp 와 같은 정렬 · 물체 3D):  tools/.venv/bin/python tools/test_depth3d.py
   C++ 쪽 같은 경우: tests/test_align_depth.cpp. sim_seg_local 데이터셋이 있으면 C++ 정렬 결과 (rs_depth_aligned) 와도 견준다."""
import json
from pathlib import Path

import cv2
import numpy as np

import depth3d

I3, T0 = np.eye(3), np.zeros(3)


def k(w, h, fx, fy, cx, cy):
    return {"width": w, "height": h, "fx": fx, "fy": fy, "cx": cx, "cy": cy}


# 같은 카메라면 그대로 (구멍 없이)
k43 = k(4, 3, 2.0, 2.0, 1.5, 1.0)
depth = np.full((3, 4), 700, np.uint16)
assert (depth3d.align_depth_to_color(depth, k43, k43, I3, T0) == depth).all()

# color 가 0.1 m 왼쪽: z 1 m 점은 2 px 오른쪽, 모서리 반올림 양 끝 포함 · 빈 곳 0 · 겹치면 가까운 것 · 카메라 뒤는 버린다
k61 = k(6, 1, 20.0, 20.0, 2.5, 0.0)
t = np.array([0.1, 0.0, 0.0])
out = depth3d.align_depth_to_color(np.array([[1000, 0, 0, 0, 0, 0]], np.uint16), k61, k61, I3, t)[0]
assert out.tolist() == [0, 0, 1000, 1000, 0, 0], out
assert depth3d.align_depth_to_color(np.array([[500, 0, 1000, 0, 0, 0]], np.uint16), k61, k61, I3, t)[0][4] == 500
assert depth3d.align_depth_to_color(np.array([[1000, 0, 0, 0, 0, 0]], np.uint16), k61, k61, I3, np.array([0.1, 0, -2.0]))[0][2] == 0

# 사원수 (x,y,z,w) = 3x3 와 같은 회전
q = [0.0, 0.0, np.sin(np.pi / 8), np.cos(np.pi / 8)]  # z 축 45°
assert np.allclose(depth3d.rotation(q), [[np.cos(np.pi / 4), -np.sin(np.pi / 4), 0], [np.sin(np.pi / 4), np.cos(np.pi / 4), 0], [0, 0, 1]])

# 스펙이 모자라면 ValueError (서버가 400)
png = cv2.imencode(".png", depth)[1].tobytes()
for bad in ({}, {"color_camera": k43}, {"color_camera": k43, "depth_camera": k43}):
    try:
        depth3d.prepare(bad, png, (4, 3))
        raise AssertionError(f"ValueError 가 나야 한다: {bad}")
    except ValueError:
        pass
assert (depth3d.prepare({"color_camera": k43, "depth_aligned": True}, png, (4, 3))[0] == depth).all()

# 바닥 위 상자 (10 x 6 cm 윗면, 바닥 위 5 cm) 를 바로 위 1 m 에서: 바닥 · 배경은 빼고 크기 · 높이 · 누움
kc = k(200, 200, 200.0, 200.0, 100.0, 100.0)
scene = np.full((200, 200), 1000, np.uint16)  # 바닥 1 m
scene[85:115, 75:125] = 950  # 윗면: 50 x 30 px = 0.95 m 에서 ~0.24 x 0.14 m → 아래 값으로 확인
obj = {"category": "can", "bbox": [350, 400, 650, 600], "polygon": [[70, 80], [130, 80], [130, 120], [70, 120]]}
camera_pose = (np.diag([1.0, -1.0, -1.0]), np.array([0.0, 0.0, 1.0]))  # 광학 +z = base -z (아래를 본다), 카메라 높이 1 m
found = depth3d.measure(obj, scene, kc, camera_pose, 0.0)
assert abs(found["base"]["top"] - 0.05) < 0.002, found
assert abs(found["base"]["size"][0] - 0.95 * 50 / 200) < 0.02 and abs(found["base"]["size"][1] - 0.95 * 30 / 200) < 0.02, found
assert found["base"]["lying"] and abs(found["base"]["yaw_deg"]) < 1.0, found  # 긴 축 = 영상 x = base x (y 만 뒤집혔다)
assert found["implausible"] is True  # 캔이 24 cm — 표시만 한다
assert all(75 <= x <= 124 and 85 <= y <= 114 for x, y in found["polygon"]), found["polygon"]  # 고친 윤곽 = 윗면만 (바닥 번짐 빠짐)

# sim_seg_local (시뮬 dataset): C++ 정렬 결과와 견주기 + 상자만 정렬한 것 = 전체 정렬
data = Path(__file__).resolve().parents[1] / "artifacts/data-maker/engines/engine-simulator-detector/sim_seg_local"
if (data / "labels.jsonl").exists():
    equal = near = total = mismatched_boxes = 0
    for line in (data / "labels.jsonl").read_text().splitlines():
        row = json.loads(line)
        dc, w, h = row["depth_camera"], row["width"], row["height"]
        raw = cv2.imread(str(data / row["depth"]), cv2.IMREAD_UNCHANGED)
        ref = cv2.imread(str(data / row["depth_aligned"]), cv2.IMREAD_UNCHANGED)
        ck, dk = depth3d.intrinsics(dict(row["camera"], width=w, height=h), "c"), depth3d.intrinsics(dc, "d")
        r, t = depth3d.pose(dc["color_from_depth"], "color_from_depth")
        full = depth3d.align_depth_to_color(raw, dk, ck, r, t)
        equal += int((full == ref).sum())
        near += int((np.abs(full.astype(int) - ref.astype(int)) <= 1).sum())
        total += full.size
        boxes = [tuple(o["bbox"]) for o in row["objects"]]
        part = depth3d.align_depth_to_color(raw, dk, ck, r, t, [depth3d.depth_window((x0 - 1, y0 - 1, x1 + 1, y1 + 1), dk, ck, r, t) for x0, y0, x1, y1 in boxes])
        mismatched_boxes += sum(not (part[y0:y1, x0:x1] == full[y0:y1, x0:x1]).all() for x0, y0, x1, y1 in boxes)
    print(f"sim_seg_local: C++ 정렬과 같은 픽셀 {100 * equal / total:.4f}% · 1 mm 안 {100 * near / total:.4f}% · 상자만 정렬이 다른 상자 {mismatched_boxes}")
    assert equal / total > 0.999 and mismatched_boxes == 0
print("ok")
