"""검출기 서버의 depth (선택): 로봇이 보낸 raw depth 를 서버가 color 에 맞추고 (engine/hardwares/realsense/align_depth.hpp 의 numpy 판) 물체마다 3D 를 잰다 → 물체 "depth3d".

요청 (detect_server.py POST /detect/<모델>): multipart 부분 "depth" = 16 비트 1 채널 PNG (mm, 0 = 없음; JSON 이면 depth_b64) + info JSON:
  color_camera     {width,height,fx,fy,cx,cy}  color 영상 px 내부값 (영상 크기와 같아야 한다)
  depth_camera     {width,height,fx,fy,cx,cy}  depth 영상 px 내부값 (depth_aligned 면 안 줘도 된다)
  color_from_depth {t:[x,y,z] m, r}  p_color = R·p_depth + t (둘 다 광학 좌표: x 오른쪽 · y 아래 · z 앞)
  depth_aligned    true 면 depth 가 이미 color 에 맞춰져 있다 (color 크기) — 정렬을 건너뛴다
  camera_pose      {t, r, floor_z}  base_link ← color 광학 (p_base = R·p_color + t). floor_z = base_link 에서 바닥 높이 (m, 기본 0). 주면 base 값도 낸다
  r 은 9 개 (3x3 행 우선) 또는 4 개 (사원수 x,y,z,w).
"""
import math

import numpy as np

BAND = 0.08         # 물체 깊이 중앙값에서 이만큼 (m) 넘게 떨어진 점은 뒤 배경 · 바닥이 번진 것
FLOOR_MARGIN = 0.01  # camera_pose 가 있으면 바닥 위 1 cm 아래 점은 바닥
# 물품 크기 (가장 긴 쪽, m) 가 이 밖이면 "implausible" — 버리지는 않는다 (캔 250 ml ~10 cm · 페트 ~20 cm · 종이팩 ~10 cm, 넉넉히)
SIZE_RANGE = {"can": (0.02, 0.20), "pet": (0.02, 0.35), "paper": (0.02, 0.25)}


def rotation(r):
    r = np.asarray(r, dtype=float).ravel()
    if r.size == 9:
        return r.reshape(3, 3)
    if r.size == 4:
        x, y, z, w = r / np.linalg.norm(r)
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    raise ValueError("r 는 9 개 (3x3 행 우선) 또는 4 개 (사원수 x,y,z,w)")


def pose(p, name):
    if not isinstance(p, dict) or "t" not in p or "r" not in p:
        raise ValueError(f"{name} 가 필요하다: {{t:[x,y,z] m, r:[9 개 행 우선 | 사원수 x,y,z,w]}}")
    t = np.asarray(p["t"], dtype=float).ravel()
    if t.size != 3:
        raise ValueError(f"{name}.t 는 [x,y,z] (m)")
    return rotation(p["r"]), t


def intrinsics(k, name):
    keys = ("width", "height", "fx", "fy", "cx", "cy")
    if not isinstance(k, dict) or any(key not in k for key in keys):
        raise ValueError(f"depth 를 주면 {name} {{width,height,fx,fy,cx,cy}} (px) 도 줘야 한다")
    out = {key: float(k[key]) for key in keys}
    out["width"], out["height"] = int(k["width"]), int(k["height"])
    if out["fx"] <= 0 or out["fy"] <= 0 or out["width"] <= 0 or out["height"] <= 0:
        raise ValueError(f"{name}: fx·fy·width·height 는 0 보다 커야 한다")
    return out


def depth_window(box, dk, ck, r, t, near=0.1):
    """color px 상자 [x0,y0,x1,y1] 에 떨어질 수 있는 depth 픽셀 범위 [x0,y0,x1,y1): 상자 네 모서리 시선의 color 깊이 near ~ ∞ 를 depth 로 투영한 바깥 상자.
    깊이에 따라 depth 위 자리는 두 끝 사이 곧은 선 위를 움직이므로 두 끝 8 점이면 다 덮는다 (near 보다 가까운 점은 빠진다 — D435 최소 거리 ~0.1 m 밖)"""
    x0, y0, x1, y1 = box
    corners = np.array([[x0, y0], [x1, y0], [x0, y1], [x1, y1]], dtype=float)
    ray = np.column_stack([(corners[:, 0] - ck["cx"]) / ck["fx"], (corners[:, 1] - ck["cy"]) / ck["fy"], np.ones(4)])
    p = np.concatenate([(ray * near - t) @ r, ray @ r])  # p_depth = Rᵀ(p_color - t) — ∞ 는 방향만
    if (p[:, 2] <= 1e-6).any():
        return 0, 0, dk["width"], dk["height"]
    u, v = dk["fx"] * p[:, 0] / p[:, 2] + dk["cx"], dk["fy"] * p[:, 1] / p[:, 2] + dk["cy"]
    return (max(0, int(u.min()) - 2), max(0, int(v.min()) - 2),
            min(dk["width"], math.ceil(u.max()) + 3), min(dk["height"], math.ceil(v.max()) + 3))


def align_depth_to_color(depth_mm, dk, ck, r, t, windows=None):
    """align_depth.hpp 그대로: depth 픽셀의 두 모서리 (u±0.5, v±0.5) 를 3D → color 로 투영해 반올림한 사각형 (양 끝 포함) 을 채운다. 겹치면 가까운 것, 빈 곳 0.
    windows: depth 픽셀 범위 [x0,y0,x1,y1) 목록 — 주면 그 안의 depth 만 옮긴다 (물체 상자 둘레만: 전체 ~12 ms → 몇 ms)"""
    valid = depth_mm > 0
    if windows is not None:
        inside = np.zeros_like(valid)
        for x0, y0, x1, y1 in windows:
            inside[y0:y1, x0:x1] = True
        valid &= inside
    v, u = np.nonzero(valid)
    mm = depth_mm[v, u].astype(np.uint32)
    z = mm / 1000.0
    cw, ch = ck["width"], ck["height"]

    def project(pu, pv):
        x, y = (pu - dk["cx"]) / dk["fx"] * z, (pv - dk["cy"]) / dk["fy"] * z
        cz = r[2, 0] * x + r[2, 1] * y + r[2, 2] * z + t[2]
        ok = cz > 1e-6
        cz = np.where(ok, cz, 1.0)
        px = ck["fx"] * (r[0, 0] * x + r[0, 1] * y + r[0, 2] * z + t[0]) / cz + ck["cx"]
        py = ck["fy"] * (r[1, 0] * x + r[1, 1] * y + r[1, 2] * z + t[1]) / cz + ck["cy"]
        return px, py, ok

    ax, ay, oka = project(u - 0.5, v - 0.5)
    bx, by, okb = project(u + 0.5, v + 0.5)
    x0 = np.clip(np.floor(np.minimum(ax, bx) + 0.5), 0, cw).astype(np.int64)
    y0 = np.clip(np.floor(np.minimum(ay, by) + 0.5), 0, ch).astype(np.int64)
    x1 = np.clip(np.floor(np.maximum(ax, bx) + 0.5), -1, cw - 1).astype(np.int64)
    y1 = np.clip(np.floor(np.maximum(ay, by) + 0.5), -1, ch - 1).astype(np.int64)
    nw, nh = x1 - x0 + 1, y1 - y0 + 1
    # shortcut: 한 depth 픽셀이 8 px 넘게 퍼지면 버린다 (C++ 는 다 채운다) — 정상 내부값이면 2~3 px. 밖에서 온 이상한 값에 메모리 · 시간이 터지지 않게
    keep = oka & okb & (nw > 0) & (nh > 0) & (nw <= 8) & (nh <= 8)
    x0, y0, nw, nh, mm = x0[keep], y0[keep], nw[keep], nh[keep], mm[keep]
    out = np.full(cw * ch, 0x10000, dtype=np.uint32)
    for dy in range(int(nh.max(initial=0))):
        for dx in range(int(nw.max(initial=0))):
            m = (dx < nw) & (dy < nh)
            np.minimum.at(out, (y0[m] + dy) * cw + x0[m] + dx, mm[m])
    out[out == 0x10000] = 0
    return out.astype(np.uint16).reshape(ch, cw)


def decode_png16(raw):
    import cv2
    depth = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if depth is None or depth.dtype != np.uint16 or depth.ndim != 2:
        raise ValueError("depth 는 16 비트 1 채널 PNG (mm, 0 = 없음)")
    return depth


def prepare(payload, raw, image_size, objects=()):
    """요청의 depth + 스펙 → (color 에 맞춘 depth mm, color 내부값, camera_pose 또는 None, floor_z). 스펙이 모자라면 ValueError (→ 400).
    정렬은 objects 상자 (0~1000) 둘레의 depth 만 한다 — 상자 안 값은 전체 정렬과 같다"""
    ck = intrinsics(payload.get("color_camera"), "color_camera")
    if (ck["width"], ck["height"]) != tuple(image_size):
        raise ValueError(f"color_camera 크기 {ck['width']}x{ck['height']} 가 영상 {image_size[0]}x{image_size[1]} 와 다르다")
    depth = decode_png16(raw)
    if payload.get("depth_aligned"):
        if depth.shape != (ck["height"], ck["width"]):
            raise ValueError(f"depth_aligned 인데 depth {depth.shape[1]}x{depth.shape[0]} 가 color 크기와 다르다")
        aligned = depth
    else:
        dk = intrinsics(payload.get("depth_camera"), "depth_camera")
        if depth.shape != (dk["height"], dk["width"]):
            raise ValueError(f"depth {depth.shape[1]}x{depth.shape[0]} 가 depth_camera {dk['width']}x{dk['height']} 와 다르다")
        r, t = pose(payload.get("color_from_depth"), "color_from_depth")
        boxes = [_pixels(o["bbox"], ck["width"], ck["height"]) for o in objects]
        aligned = align_depth_to_color(depth, dk, ck, r, t, [depth_window((x0 - 1, y0 - 1, x1 + 1, y1 + 1), dk, ck, r, t) for x0, y0, x1, y1 in boxes])
    cam = payload.get("camera_pose")
    base = pose(cam, "camera_pose") if cam is not None else None
    return aligned, ck, base, float(cam.get("floor_z", 0.0)) if cam is not None else 0.0


def _pixels(bbox, w, h):
    """bbox (0~1000) → color px [x0,y0,x1,y1)"""
    return (max(0, int(bbox[0] * w / 1000)), max(0, int(bbox[1] * h / 1000)),
            min(w, math.ceil(bbox[2] * w / 1000)), min(h, math.ceil(bbox[3] * h / 1000)))


def _extent(points, low=2, high=98):
    """주축 (공분산 고유벡터, 긴 것부터) 마다 2~98 백분위 폭 (m) · 주축"""
    centered = points - points.mean(0)
    _, vectors = np.linalg.eigh(np.cov(centered.T))
    vectors = vectors[:, ::-1]
    proj = centered @ vectors
    lo, hi = np.percentile(proj, [low, high], 0)
    return hi - lo, vectors


def _r(values, digits=3):
    return [round(float(v), digits) for v in values]


def measure(obj, aligned, ck, base=None, floor_z=0.0):
    """물체 하나의 depth3d: 윤곽 (없으면 bbox) 안 depth 의 중앙값에서 BAND 안 점만 (배경 · 바닥 번짐 빼기) → 광학 · base_link 3D"""
    import cv2
    x0, y0, x1, y1 = _pixels(obj["bbox"], aligned.shape[1], aligned.shape[0])
    if x1 <= x0 or y1 <= y0:
        return None
    sub = aligned[y0:y1, x0:x1]
    mask = np.ones(sub.shape, dtype=bool)
    if obj.get("polygon") and len(obj["polygon"]) >= 3:
        canvas = np.zeros(sub.shape, dtype=np.uint8)
        cv2.fillPoly(canvas, [np.asarray(obj["polygon"], dtype=np.int32) - (x0, y0)], 1)
        mask = canvas.astype(bool)
    region = int(mask.sum())
    valid = mask & (sub > 0)
    out = {"valid_ratio": round(int(valid.sum()) / max(1, region), 3), "points": 0}
    if valid.sum() < 10:
        return out
    median = float(np.median(sub[valid]))
    keep = valid & (np.abs(sub.astype(np.float64) - median) <= BAND * 1000.0)
    ys, xs = np.nonzero(keep)
    z = sub[ys, xs] / 1000.0
    pts = np.column_stack([(xs + x0 - ck["cx"]) / ck["fx"] * z, (ys + y0 - ck["cy"]) / ck["fy"] * z, z])
    if base is not None:
        r, t = base
        pb = pts @ r.T + t
        solid = pb[:, 2] - floor_z >= FLOOR_MARGIN
        keep[ys[~solid], xs[~solid]] = False
        pts, pb = pts[solid], pb[solid]
    out["points"] = int(len(pts))
    out["depth_m"] = round(median / 1000.0, 3)
    if len(pts) < 10:
        return out
    size, _ = _extent(pts)
    out["optical"] = {"center": _r(np.median(pts, 0)), "size": _r(size)}
    longest = float(size[0])
    if base is not None:
        flat, axes = _extent(pb[:, :2])
        yaw = math.degrees(math.atan2(axes[1, 0], axes[0, 0]))
        yaw = (yaw + 90.0) % 180.0 - 90.0
        top = float(np.percentile(pb[:, 2], 98)) - floor_z  # 윗면 (잡음 한 점에 흔들리지 않게)
        center = np.median(pb, 0)
        out["base"] = {"center": _r(center), "size": _r([flat[0], flat[1], top]), "top": round(top, 3),
                       "yaw_deg": round(yaw, 1), "lying": bool(flat[0] > top)}
        longest = max(float(flat[0]), top)
    if obj.get("polygon") is not None:  # 고친 윤곽: 남은 점만의 바깥 테두리 (40 점 이하)
        contours = cv2.findContours(keep.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        if contours:
            contour = max(contours, key=cv2.contourArea)
            eps = max(1.0, 0.005 * cv2.arcLength(contour, True))
            poly = cv2.approxPolyDP(contour, eps, True)
            while len(poly) > 40:
                eps *= 1.5
                poly = cv2.approxPolyDP(contour, eps, True)
            out["polygon"] = (poly.reshape(-1, 2) + (x0, y0)).astype(int).tolist()
    lo, hi = SIZE_RANGE.get(obj.get("category"), (0.0, math.inf))
    out["implausible"] = not lo <= longest <= hi
    return out


def annotate(objects, aligned, ck, base=None, floor_z=0.0):
    for obj in objects:
        found = measure(obj, aligned, ck, base, floor_z)
        if found is not None:
            obj["depth3d"] = found
    return objects
