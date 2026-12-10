#!/usr/bin/env python3
"""data-maker labeler — Grounding DINO / YOLO 자동 라벨 + SAM 다듬기 + 손으로 bbox 수정.

  ./data-maker/labeler/setting-venv.sh      # 최초 1회
  ./data-maker/labeler/run-labeler.sh
  → http://127.0.0.1:7860/

- data-maker 세션 폴더(artifacts/data-maker/session_...)를 고르면 rs_color/pi_color 사진을 읽는다.
- 처음 보는 사진은 Grounding DINO 또는 YOLO가 bbox 초안을 잡고, 사람이 박스를 고치고 클래스를 바꾼다.
- 선택한 박스는 SAM2(없으면 SAM1)로 마스크를 뽑아 bbox를 다듬고, 마스크 PCA 로 누움·긴 축 방향(axis_deg)도 채운다.
- 저장: <세션>/labels.jsonl  (ml/detector/train.py 가 그대로 읽는 형식)
    {"image":"01_forward/rs_color/0001.jpg","width":640,"height":480,
     "objects":[{"category":"can","variant":"can/coca_cola_250ml","bbox":[x0,y0,x1,y1],
                 "visible":true,"visible_ratio":1.0,"score":0.42,
                 "lying":true,"axis_deg":30.0,"polygon":[[x,y],...]}]}
  polygon = 보이는 윤곽 (원본 px, 선택) — 시뮬 라벨은 처음부터 있고, 손 라벨은 상자를 그리면 SAM 마스크로 채운다. 없으면 bbox 만 (yolo-seg 는 bbox 네 꼭짓점)
  lying = 바닥에 누움(방향이 뜻이 있다) / axis_deg = 화면 속 긴 축, 화면 +x 에서 +y(아래)로 도, (-90, 90]. 서 있거나 모르면 null.

모델은 처음 사용할 때 내려받는다. 장치는 CUDA → MPS → CPU 순서로 내려간다.
브라우저는 표준 라이브러리 http.server 로만 띄운다.
"""
from __future__ import annotations

import argparse
import ast
import json
import math
import mimetypes
import os
import re
import shutil
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from PIL import Image

HERE = Path(__file__).resolve()
WS = HERE.parents[2]  # srf-recycling-ws (data-maker/labeler/ 아래)
sys.path.append(str(WS / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import export as dataset_export  # noqa: E402  (같은 폴더: 세션 라벨 → train.py 데이터셋)
import detector as srf_detector  # noqa: E402  (우리 검출기 — detect_server 와 같은 코드)
DEFAULT_ROOT = WS / "artifacts" / "data-maker"
DETECTOR_TRAIN = WS / "ml" / "detector" / "train.py"
HTML_FILE = HERE.with_name("labeler.html")

MODEL_NAME = "IDEA-Research/grounding-dino-tiny"
DEFAULT_YOLO_MODEL = os.environ.get("SRF_LABELER_YOLO", "yolo11n.pt")
DEFAULT_EXCLUDE = os.environ.get("SRF_LABELER_EXCLUDE", "round box")
# 우리가 실제로 라벨할 대상만 남긴다. 비우면 include 필터를 쓰지 않는다.
DEFAULT_INCLUDE = os.environ.get("SRF_LABELER_INCLUDE", "can, pet, paper, bin, tag, cardboard")  # 재활용 3종 + 회수통·태그·상자(가상벽)
# D435 는 손목에 달려 있어 그립퍼가 항상 화면 아래쪽 같은 위치에 보인다.
# 자동 라벨 결과에 obstacle/gripper 박스를 하나 추가한다 (정적 ROI).
GRIPPER_BOX = (0.28, 0.46, 1.00, 1.00)  # normalized x0,y0,x1,y1 — 오른쪽 손가락이 화면 오른쪽 끝까지 온다
DEFAULT_GRIPPER_DETECT = os.environ.get("SRF_LABELER_GRIPPER_DETECT", "1") != "0"
MATCHA_GREEN_RATIO = float(os.environ.get("SRF_LABELER_MATCHA_GREEN_RATIO", "0.5"))
DEFAULT_PROMPT = (
    "aluminum can. crushed aluminum can. plastic bottle. milk carton. "
    "crushed milk carton. cardboard box. recycling bin. april tag."
)
CLASSES_FALLBACK = [
    "paper/crushed_choco_emong_190ml", "paper/crushed_matcha_emong_190ml",
    "can/coca_cola_250ml", "can/crushed_coca_cola_250ml",
    "pet/monster_ball_soda_220ml", "pet/monster_ball_soda_220ml_bare",
    "paper/choco_emong_190ml", "paper/matcha_emong_190ml", "obstacle/cardboard_box",
    "bin/can", "bin/pet", "bin/paper", "tag/30", "tag/31", "tag/32",
]
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}


def load_classes() -> list[str]:
    """ml/detector/train.py 의 CLASSES 를 그대로 읽는다 (학습 클래스와 어긋나지 않게)."""
    try:
        tree = ast.parse(DETECTOR_TRAIN.read_text(encoding="utf-8"))
        for node in tree.body:
            if isinstance(node, ast.Assign) and any(
                isinstance(target, ast.Name) and target.id == "CLASSES" for target in node.targets
            ):
                value = ast.literal_eval(node.value)
                if isinstance(value, list) and value and all(isinstance(item, str) for item in value):
                    return value
    except Exception:
        pass
    return list(CLASSES_FALLBACK)


def natural_key(path: Path):
    stem = path.stem
    return (0, int(stem)) if stem.isdigit() else (1, stem)


def resolve_root(text: str | None) -> Path:
    root = Path(text).expanduser() if text else DEFAULT_ROOT
    if not root.is_absolute():
        root = (Path.cwd() / root).resolve()
    return root.resolve()


WORK_NAME, ENGINES_NAME = "labeling", "engines"  # 엔진 원본(읽기 전용) / 가져와서 고치는 작업 복사본


def resolve_session(root: Path, text: str | None) -> Path:
    if not text:
        raise ValueError("세션 경로가 없다")
    path = Path(text).expanduser()
    if not path.is_absolute():
        # root 바로 아래, cwd, 그리고 engines/<name>/ 아래(한 단계 더) 순서로 찾는다.
        candidates = [root / path, Path.cwd() / path, *root.glob(f"*/{path}"), *root.glob(f"*/*/{path}")]
        path = next((candidate for candidate in candidates if candidate.exists()), root / path)
    path = path.resolve()
    if not path.is_dir():
        raise ValueError(f"세션 폴더가 아니다: {path}")
    if path.is_relative_to(root / ENGINES_NAME):  # 원본은 열지도 쓰지도 않는다 — 가져와서 고친다
        raise ValueError(f"엔진 원본이다: {path} — '가져오기'로 복사해 온 뒤 고친다")
    if not (
        (path / "session.json").exists()
        or (path / "frames.jsonl").exists()
        or any(path.glob("*/rs_color"))
    ):
        raise ValueError(f"data-maker 세션이 아니다: {path}")
    return path


def resolve_rel(session: Path, rel: str) -> Path:
    if not rel:
        raise ValueError("파일 경로가 없다")
    candidate = (session / rel).resolve()
    if candidate != session and session not in candidate.parents:
        raise ValueError("세션 밖 경로는 열 수 없다")
    if not candidate.is_file():
        raise ValueError(f"파일이 없다: {rel}")
    return candidate


def read_labels(path: Path) -> dict:
    labels: dict[str, dict] = {}
    if not path.exists():
        return labels
    try:
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                line = line.strip()
                if not line:
                    continue
                item = json.loads(line)
                image = item.get("image")
                if isinstance(image, str) and image:
                    item["image"] = Path(image).as_posix()
                    labels[item["image"]] = item
    except Exception:
        # 깨진 파일은 서버를 죽이지 않는다. 수정 전에 백업을 남긴다.
        backup = path.with_suffix(path.suffix + ".broken")
        try:
            path.replace(backup)
        except Exception:
            pass
    return labels


def write_labels(path: Path, labels: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        try:
            path.with_suffix(path.suffix + ".bak").write_bytes(path.read_bytes())
        except Exception:
            pass
    tmp = path.with_suffix(path.suffix + ".tmp")
    with tmp.open("w", encoding="utf-8") as stream:
        for image in sorted(labels):
            stream.write(json.dumps(labels[image], ensure_ascii=False) + "\n")
    os.replace(tmp, path)


def _project(cam: dict, point) -> tuple[float, float] | None:
    """월드 점 → 원본 이미지 픽셀. cam 은 라벨의 camera (fx·fy·cx·cy·world_from_optical)."""
    t = cam["world_from_optical"]["t"]
    r = cam["world_from_optical"]["r"]  # 3x3 행 우선 (world_from_optical)
    p = (point[0] - t[0], point[1] - t[1], point[2] - t[2])
    q = [r[0] * p[0] + r[3] * p[1] + r[6] * p[2],
         r[1] * p[0] + r[4] * p[1] + r[7] * p[2],
         r[2] * p[0] + r[5] * p[1] + r[8] * p[2]]  # Rᵀp
    if q[2] <= 0.02:
        return None
    return cam["fx"] * q[0] / q[2] + cam["cx"], cam["fy"] * q[1] / q[2] + cam["cy"]


def _world_from_camera(cam: dict, q) -> tuple[float, float, float]:
    """카메라(광학) 좌표 → 월드. world = R q + t."""
    r = cam["world_from_optical"]["r"]
    t = cam["world_from_optical"]["t"]
    return (r[0] * q[0] + r[1] * q[1] + r[2] * q[2] + t[0],
            r[3] * q[0] + r[4] * q[1] + r[5] * q[2] + t[1],
            r[6] * q[0] + r[7] * q[1] + r[8] * q[2] + t[2])


CYLINDER_PREFIXES = ("can/", "pet/")


def _object_frame(obj: dict) -> tuple[tuple, tuple, tuple]:
    """물체 로컬 (front, left, top) 월드 단위벡터.
    누운 물체(원통·종이팩): top=긴 축 +(뚜껑/스파우트), bottom=-축, front=인쇄면(로고) 쪽, left/right=그 좌우.
    선 물체·박스: top=월드 +z, front=+yaw(앞면 법선)."""
    yaw = float(obj.get("yaw", 0.0))
    c, s = math.cos(yaw), math.sin(yaw)
    if obj.get("lying"):
        roll = float(obj.get("roll") or 0.0)
        cr, sr = math.cos(roll), math.sin(roll)
        # 시뮬레이터 몸 자세 = yaw * Ry(90°) * Rz(roll): 로컬 x=front, y=left, z=top
        top = (c, s, 0.0)
        front = (-sr * s, sr * c, -cr)
        left = (-cr * s, cr * c, sr)
    else:
        top = (0.0, 0.0, 1.0)
        front = (c, s, 0.0)
        left = (-s, c, 0.0)
    return front, left, top


def face_markers(cam: dict, obj: dict) -> dict | None:
    """물체 로컬 면 front/back/left/right/top/bottom 의 화면 방향과 가시성."""
    world, yaw = obj.get("world"), obj.get("yaw")
    if not isinstance(world, (list, tuple)) or len(world) < 2 or not isinstance(yaw, (int, float)):
        return None
    camera_xyz = obj.get("camera_xyz")
    if isinstance(camera_xyz, (list, tuple)) and len(camera_xyz) == 3 and camera_xyz[2] > 0:
        center = _world_from_camera(cam, camera_xyz)  # 정확한 물체 중심 (데이터 공장이 넣어 둔 광학 좌표)
    else:
        z = float(world[2] if len(world) > 2 else 0.0)
        z += 0.1025 if str(obj.get("variant", "")).startswith("obstacle/") else 0.04
        center = (float(world[0]), float(world[1]), z)
    center_screen = _project(cam, center)
    if center_screen is None:
        return None
    f, l, t = _object_frame(obj)
    dirs = {
        "front": f, "back": (-f[0], -f[1], -f[2]),
        "left": l, "right": (-l[0], -l[1], -l[2]),
        "top": t, "bottom": (-t[0], -t[1], -t[2]),
    }
    cam_pos = cam["world_from_optical"]["t"]
    view = (cam_pos[0] - center[0], cam_pos[1] - center[1], cam_pos[2] - center[2])
    faces = {}
    for name, direction in dirs.items():
        distance = 0.07 if name in ("front", "back", "left", "right") else 0.05
        tip = (center[0] + direction[0] * distance, center[1] + direction[1] * distance, center[2] + direction[2] * distance)
        screen = _project(cam, tip)
        if screen is None:
            continue
        visible = direction[0] * view[0] + direction[1] * view[1] + direction[2] * view[2] > 0.0
        dx, dy = screen[0] - center_screen[0], screen[1] - center_screen[1]
        length = math.hypot(dx, dy)
        if length < 1.5:  # 화면에서 이동이 거의 없다 (위/아래 — 시선 방향): UI 가 배지로 그린다
            faces[name] = {"visible": bool(visible)}
        else:
            faces[name] = {"dx": round(dx, 1), "dy": round(dy, 1), "visible": bool(visible)}  # 원본 이미지 px — 길이가 원근
    return {"center": {"x": round(center_screen[0], 1), "y": round(center_screen[1], 1)}, "faces": faces}


def attach_faces(labels: dict) -> None:
    """세션을 읽을 때 물체마다 faces 를 붙인다 (파일에는 쓰지 않는다)."""
    for row in labels.values():
        cam = row.get("camera")
        if not isinstance(cam, dict):
            continue
        for obj in row.get("objects", []):
            if isinstance(obj, dict):
                markers = face_markers(cam, obj)
                if markers:
                    obj["faces"] = markers


def session_info(root: Path, path: Path) -> dict:
    phases: list[dict] = []
    meta = {}
    meta_path = path / "session.json"
    if meta_path.exists():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except Exception:
            meta = {}
    for step in meta.get("steps", []) if isinstance(meta.get("steps"), list) else []:
        directory = step.get("dir")
        if isinstance(directory, str) and directory:
            phases.append({"dir": directory, "title": step.get("title", directory), "count": step.get("count", 0)})
    known = {item["dir"] for item in phases}
    for directory in sorted(path.iterdir()):
        if not directory.is_dir() or directory.name in known:
            continue
        if list(directory.glob("rs_color/*")) or list(directory.glob("pi_color/*")):
            phases.append({"dir": directory.name, "title": directory.name, "count": 0})
            known.add(directory.name)

    images: list[dict] = []
    for phase in phases:
        phase_dir = path / phase["dir"]
        for camera in ("rs_color", "pi_color"):
            camera_dir = phase_dir / camera
            if not camera_dir.is_dir():
                continue
            files = sorted(
                (item for item in camera_dir.iterdir() if item.suffix.lower() in IMAGE_SUFFIXES),
                key=natural_key,
            )
            for image in files:
                key = f"{phase['dir']}/{camera}/{image.name}"
                depth = ""
                if camera == "rs_color":
                    depth_path = phase_dir / "rs_depth_vis" / (image.stem + ".jpg")
                    if depth_path.is_file():
                        depth = f"{phase['dir']}/rs_depth_vis/{depth_path.name}"
                images.append(
                    {
                        "key": key,
                        "phase": phase["dir"],
                        "title": phase["title"],
                        "camera": camera,
                        "name": image.name,
                        "depth": depth,
                    }
                )
    labels = read_labels(path / "labels.jsonl")
    attach_faces(labels)
    return {
        "ok": True,
        "root": str(root),
        "path": str(path),
        "name": path.name,
        "phases": phases,
        "images": images,
        "labels": labels,
    }


def _is_session(path: Path) -> bool:
    return path.is_dir() and ((path / "session.json").exists() or (path / "frames.jsonl").exists())


def session_dirs(root: Path, depth: int = 3):
    """root 아래 세션 폴더. artifacts/data-maker/engines/<engine>/<session> 처럼 한두 단계 더 들어간 것도 찾는다."""
    def walk(path: Path, level: int):
        if not path.is_dir():
            return
        for child in sorted(path.iterdir()):
            if not child.is_dir():
                continue
            if _is_session(child):
                yield child
            elif level < depth:
                yield from walk(child, level + 1)

    yield from walk(root, 0)


def list_sessions(root: Path, base: Path | None = None) -> dict:
    """기본은 작업 복사본(root/labeling)만. base 를 주면 거기(예: root/engines 원본)."""
    base = base or root / WORK_NAME
    sessions = []
    for path in session_dirs(base):
        images = sum(
            1
            for phase in path.iterdir()
            if phase.is_dir()
            for camera in ("rs_color", "pi_color")
            for item in (phase / camera).glob("*")
            if item.suffix.lower() in IMAGE_SUFFIXES
        )
        labels = 0
        labels_path = path / "labels.jsonl"
        if labels_path.exists():
            try:
                labels = sum(1 for line in labels_path.open(encoding="utf-8") if line.strip())
            except Exception:
                labels = 0
        sessions.append(
            {
                "path": str(path),
                "name": path.name,
                "images": images,
                "labels": labels,
                "mtime": path.stat().st_mtime,
            }
        )
    sessions.sort(key=lambda item: item["mtime"], reverse=True)
    return {"ok": True, "root": str(root), "sessions": sessions}


DATASETS_DIR = WS / "artifacts" / "datasets" / "data-maker"


def import_session(root: Path, source: str, name: str) -> dict:
    """엔진 원본 세션 폴더를 통째로 root/labeling/<name> 으로 복사한다 (이미 있으면 거부 — 덮어쓰지 않는다)."""
    src = Path(source).expanduser().resolve()
    if not (_is_session(src) and src.is_relative_to((root / ENGINES_NAME).resolve())):
        raise ValueError(f"{ENGINES_NAME} 아래 세션이 아니다: {src}")
    name = (name or src.name).strip()
    if not re.fullmatch(r"[A-Za-z0-9._-]{1,80}", name) or name.startswith("."):
        raise ValueError("이름은 영문·숫자·._- 만")
    dest = root / WORK_NAME / name
    if dest.exists():
        raise ValueError(f"이미 있다: {dest} — 다른 이름을 쓴다 (덮어쓰지 않는다)")
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(src, dest)
    (dest / IMPORTED_FROM).write_text(str(src) + "\n", encoding="utf-8")  # 원본으로 복구할 때 쓴다
    return {"ok": True, "path": str(dest), "name": name}


IMPORTED_FROM = "imported_from.txt"


def source_of(root: Path, session: Path) -> Path:
    """가져온 작업 세션의 엔진 원본 세션 — imported_from.txt, 없으면 (이 기능 전에 가져온 것) engines 아래 같은 이름."""
    marker = session / IMPORTED_FROM
    candidates = [Path(marker.read_text(encoding="utf-8").strip())] if marker.exists() else []
    candidates += sorted((root / ENGINES_NAME).glob(f"*/{session.name}"))
    for src in candidates:
        if _is_session(src) and (src / "labels.jsonl").exists():
            return src
    raise ValueError(f"원본 세션을 못 찾았다: {session.name} (가져온 세션만 복구할 수 있다)")


def restore_labels(root: Path, session: Path, images: list | None) -> dict:
    """원본 라벨로 되돌린다 — images 가 없으면 전체. 원본에 없는 사진은 라벨을 지운다. 고치기 전 파일은 labels.jsonl.bak 로 남는다 (write_labels)."""
    src = source_of(root, session)
    original = read_labels(src / "labels.jsonl")
    labels = read_labels(session / "labels.jsonl")
    keys = [Path(str(k)).as_posix() for k in images] if images else sorted(set(original) | set(labels))
    for key in keys:
        if key in original:
            labels[key] = original[key]
        else:
            labels.pop(key, None)
    write_labels(session / "labels.jsonl", labels)
    return {"ok": True, "restored": len(keys), "source": str(src), "labels": labels}


def export_info(root: Path) -> dict:
    """내보내기 창에 보여 줄 세션별 라벨 현황과 다음 버전 이름."""
    sessions = []
    for item in list_sessions(root)["sessions"]:
        labels = read_labels(Path(item["path"]) / "labels.jsonl")
        done = sum(1 for row in labels.values() if row.get("source") != "auto")
        sessions.append({"path": item["path"], "name": item["name"], "labeled": len(labels), "done": done})
    taken = {p.name for p in DATASETS_DIR.iterdir()} if DATASETS_DIR.is_dir() else set()
    number = 1
    while f"v{number}" in taken:
        number += 1
    return {"ok": True, "sessions": sessions, "next": f"v{number}", "out_root": str(DATASETS_DIR),
            "python": "ml/.venv/bin/python"}


def export_dataset(root: Path, session_paths: list, name: str, include_auto: bool) -> dict:
    if not re.fullmatch(r"[A-Za-z0-9._-]{1,40}", name or "") or name.startswith("."):
        raise ValueError("이름은 영문·숫자·._- 만 (예: v2)")
    out = DATASETS_DIR / name
    if (out / "train" / "labels.jsonl").exists():
        raise ValueError(f"이미 있는 데이터셋이다: {out} — 다른 이름을 쓴다 (덮어쓰지 않는다)")
    sessions = [resolve_session(root, text) for text in session_paths]
    if not sessions:
        raise ValueError("세션을 하나 이상 고른다")
    for session in sessions:
        if not (session / "labels.jsonl").exists():
            raise ValueError(f"라벨이 없는 세션이다: {session.name}")
    counts = dataset_export.export(sessions, out, include_auto)
    classes: dict[str, int] = {}
    for split in counts:
        for line in (out / split / "labels.jsonl").open(encoding="utf-8"):
            for obj in json.loads(line)["objects"]:
                if obj.get("visible", True):
                    classes[obj["variant"]] = classes.get(obj["variant"], 0) + 1
    rel = out.relative_to(WS).as_posix()
    return {"ok": True, "out": rel, "counts": counts, "classes": classes,
            "command": f"ml/.venv/bin/python ml/detector/train.py --data {rel} --out artifacts/ml/detector/runs/dm-{name} --epochs 40"}


def clamp_box(bbox, width: int, height: int):
    if not isinstance(bbox, (list, tuple)) or len(bbox) != 4:
        return None
    try:
        x0, y0, x1, y1 = (float(value) for value in bbox)
    except (TypeError, ValueError):
        return None
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    x0 = max(0.0, min(float(width), x0))
    x1 = max(0.0, min(float(width), x1))
    y0 = max(0.0, min(float(height), y0))
    y1 = max(0.0, min(float(height), y1))
    if x1 - x0 < 2 or y1 - y0 < 2:
        return None
    return [round(x0, 1), round(y0, 1), round(x1, 1), round(y1, 1)]


def norm_axis(deg: float) -> float:
    """축 방향(앞뒤 구분 없음) → (-90, 90] 도."""
    deg = float(deg) % 180.0
    return round(deg - 180.0 if deg > 90.0 else deg, 1)


ELONGATION_LYING = 1.6  # 마스크 긴 축/짧은 축(표준편차 비) 이 이 이상이면 누워 있다고 본다


def mask_axis(mask) -> dict | None:
    """SAM 마스크 픽셀 좌표의 PCA → {"lying", "axis_deg", "elongation"}. 픽셀이 너무 적으면 None (추측하지 않는다).
    axis_deg 는 큰 고유벡터 방향 (화면 +x 에서 +y(아래)로, (-90, 90])."""
    import numpy as np
    ys, xs = np.nonzero(np.asarray(mask) > 0.5)
    if len(xs) < 20:
        return None
    values, vectors = np.linalg.eigh(np.cov(np.stack([xs, ys]).astype(np.float64)))  # 오름차순
    elongation = float(np.sqrt(values[1] / max(values[0], 1e-9)))
    if elongation < ELONGATION_LYING:
        return {"lying": False, "axis_deg": None, "elongation": round(elongation, 2)}
    vx, vy = vectors[:, 1]
    return {"lying": True, "axis_deg": norm_axis(np.degrees(np.arctan2(vy, vx))), "elongation": round(elongation, 2)}


def mask_polygon(mask, max_points: int = 80) -> list[list[float]] | None:
    """SAM 마스크의 바깥 윤곽 (가장 큰 덩어리) → [[x,y],...] 원본 px, 점 max_points 개 이하. 없으면 None.
    tools/detector.py yolo-seg 와 같은 방식이지만 라벨이라 더 촘촘히 (eps 0.7 px~, 모양이 상자처럼 뭉개지지 않게)."""
    import cv2
    import numpy as np
    contours = cv2.findContours((np.asarray(mask) > 0.5).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    eps = max(0.7, 0.002 * cv2.arcLength(contour, True))
    poly = cv2.approxPolyDP(contour, eps, True)
    while len(poly) > max_points:
        eps *= 1.5
        poly = cv2.approxPolyDP(contour, eps, True)
    return [[float(x), float(y)] for x, y in poly.reshape(-1, 2)] if len(poly) >= 3 else None


def clamp_polygon(points, width: int, height: int):
    """[[x,y],...] (3 점 이상, 유한한 수) → 화면 안으로 자른 다각형 (소수 1 자리). 아니면 None."""
    if not isinstance(points, list) or len(points) < 3:
        return None
    out = []
    for p in points:
        if not (isinstance(p, (list, tuple)) and len(p) == 2 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in p)):
            return None
        out.append([round(max(0.0, min(float(width), float(p[0]))), 1), round(max(0.0, min(float(height), float(p[1]))), 1)])
    return out


def normalize_objects(objects, classes: list[str], width: int, height: int) -> list[dict]:
    out = []
    for item in objects if isinstance(objects, list) else []:
        if not isinstance(item, dict):
            continue
        variant = item.get("variant")
        if not isinstance(variant, str) or variant not in classes:
            variant = classes[0]
        bbox = clamp_box(item.get("bbox"), width, height)
        if bbox is None:
            continue
        # 옛 라벨(필드 없음)은 서 있음·모름. 누운 물체와 박스(장애물)는 긴 축이 뜻이 있다.
        lying = bool(item.get("lying", False))
        allow_axis = lying or variant.startswith("obstacle/")
        axis = item.get("axis_deg")
        axis = norm_axis(axis) if allow_axis and isinstance(axis, (int, float)) and math.isfinite(axis) else None
        direction = item.get("direction")
        if direction not in ("U", "D", "L", "R"):
            direction = None
        manual = {}
        for field in ("face_front_deg", "face_top_deg", "axis_len_px"):
            value = item.get(field)
            if isinstance(value, (int, float)) and math.isfinite(value):
                manual[field] = float(value)
        # 수동 면 틀: {front, left, top: [dx, dy]} 원본 px (back/right/bottom 은 반대 벡터)
        hidden = item.get("face_hidden")
        if isinstance(hidden, list):  # 사람이 "안 보이는 면" 으로 지정한 것
            manual["face_hidden"] = [n for n in dict.fromkeys(hidden) if n in ("front", "back", "left", "right", "top", "bottom")]
        face_vec = item.get("face_vec")
        if isinstance(face_vec, dict) and all(
            isinstance(face_vec.get(axis), (list, tuple)) and len(face_vec[axis]) == 2
            and all(isinstance(v, (int, float)) and math.isfinite(v) for v in face_vec[axis])
            for axis in ("front", "left", "top")
        ):
            manual["face_vec"] = {axis: [float(face_vec[axis][0]), float(face_vec[axis][1])] for axis in ("front", "left", "top")}
        polygon = clamp_polygon(item.get("polygon"), width, height)  # 보이는 윤곽 (시뮬 dataset.cpp · SAM) — ml/yolo-seg/convert.py 가 쓴다
        out.append(
            {
                "category": variant.split("/", 1)[0],
                "variant": variant,
                "bbox": bbox,
                "visible": bool(item.get("visible", True)),
                "visible_ratio": float(item.get("visible_ratio", 1.0) or 1.0),
                **({"score": round(float(item["score"]), 4)} if isinstance(item.get("score"), (int, float)) else {}),
                "lying": lying,
                "axis_deg": axis,
                **({"polygon": polygon} if polygon else {}),
                **({"direction": direction} if direction else {}),
                **manual,
            }
        )
    return out


def iou(a, b):
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def variant_for(text: str, classes: list[str]) -> str:
    """Grounding DINO 텍스트 라벨 → detector 클래스 (사람이 UI에서 정확한 variant로 고친다)."""
    text = (text or "").lower()
    choices = [
        (("april tag", "tag"), "tag/30"),
        (("recycling bin", "bin"), "bin/can"),
        (("crushed milk", "crushed carton"), "paper/crushed_choco_emong_190ml"),
        (("milk carton", "carton", "milk", "paper"), "paper/choco_emong_190ml"),
        (("plastic bottle", "bottle", "plastic"), "pet/monster_ball_soda_220ml"),
        (("crushed",), "can/crushed_coca_cola_250ml"),
        (("aluminum can", "can", "aluminum"), "can/coca_cola_250ml"),
        (("cardboard box", "cardboard"), "obstacle/cardboard_box"),  # 맨 "box" 는 round box 오탐이 많아 뺀다
    ]
    for words, variant in choices:
        if any(word in text for word in words) and variant in classes:
            return variant
    return ""  # 모르는 텍스트 (round box 등) 는 classes[0] 로 만들지 않고 버린다.


def green_ratio(image: Image.Image, bbox: list[float]) -> float:
    """bbox 안에서 초록색(채도 있는 픽셀 기준) 비율. 말차에몽 판별에 쓴다."""
    import numpy as np
    x0, y0, x1, y1 = (int(round(value)) for value in bbox)
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(image.width, x1), min(image.height, y1)
    if x1 <= x0 or y1 <= y0:
        return 0.0
    hsv = np.asarray(image.crop((x0, y0, x1, y1)).convert("HSV"), dtype=np.uint8)
    hue, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    colored = (sat >= 50) & (val >= 30)
    total = int(colored.sum())
    if total == 0:
        return 0.0
    # PIL HSV hue: 0..255 = 0..360°. 초록/연두 대략 35..125 (50°..176°)
    green = colored & (hue >= 35) & (hue <= 125)
    return float(green.sum()) / float(total)


def paper_variant_by_color(image: Image.Image, bbox: list[float], variant: str, classes: list[str]) -> str:
    """초코에몽으로 잡힌 종이팩이 초록색 위주면 말차에몽으로 바꾼다."""
    swap = {"paper/choco_emong_190ml": "paper/matcha_emong_190ml",
            "paper/crushed_choco_emong_190ml": "paper/crushed_matcha_emong_190ml"}
    if variant not in swap or swap[variant] not in classes:
        return variant
    return swap[variant] if green_ratio(image, bbox) >= MATCHA_GREEN_RATIO else variant


class AutoLabeler:
    """Grounding DINO 지연 로딩 + 직렬 추론 (CUDA → MPS → CPU, 실패하면 CPU)."""

    def __init__(self, model_name: str = MODEL_NAME):
        self.model_name = model_name
        self.lock = threading.Lock()
        self.processor = None
        self.model = None
        self.torch = None
        self.device = "cpu"
        self.loaded = False
        self.error = ""

    def load(self):
        if self.loaded:
            return
        import torch
        from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor

        self.torch = torch
        self.processor = AutoProcessor.from_pretrained(self.model_name)
        self.model = AutoModelForZeroShotObjectDetection.from_pretrained(self.model_name)
        device = "cuda" if torch.cuda.is_available() else ("mps" if torch.backends.mps.is_available() else "cpu")
        try:
            self.model.to(device)
            self.device = device
        except Exception as error:
            print(f"[labeler] Grounding DINO {device} 실패 → cpu: {error}", flush=True)
            self.model.to("cpu")
            self.device = "cpu"
        self.model.eval()
        self.loaded = True

    def detect(self, image: Image.Image, prompt: str, box_threshold: float, text_threshold: float,
               classes: list[str]) -> tuple[list[dict], str]:
        prompt = (prompt or DEFAULT_PROMPT).strip()
        if not prompt.endswith("."):
            prompt += "."
        with self.lock:
            self.load()
            torch = self.torch
            try:
                return self._run(image, prompt, box_threshold, text_threshold, classes, self.device), self.device
            except Exception as error:
                if self.device == "cpu":
                    self.error = str(error)
                    raise
                # CUDA/MPS에서 지원하지 않는 op·메모리 부족이면 CPU로 내려간다 (다시 올리지 않는다).
                print(f"[labeler] Grounding DINO {self.device} 실행 실패 → cpu: {error}", flush=True)
                self.error = str(error)
                self.model.to("cpu")
                self.device = "cpu"
                return self._run(image, prompt, box_threshold, text_threshold, classes, "cpu"), "cpu"

    def _run(self, image, prompt, box_threshold, text_threshold, classes, device):
        inputs = self.processor(images=image, text=prompt, return_tensors="pt").to(device)
        with self.torch.no_grad():
            outputs = self.model(**inputs)
        result = self.processor.post_process_grounded_object_detection(
            outputs,
            inputs.input_ids,
            threshold=max(0.01, min(0.99, float(box_threshold))),
            text_threshold=max(0.01, min(0.99, float(text_threshold))),
            target_sizes=[image.size[::-1]],
        )[0]
        scores = result.get("scores", [])
        boxes = result.get("boxes", [])
        texts = result.get("text_labels")
        if texts is None:
            texts = result.get("labels", [""] * len(scores))
        objects = []
        for box, score, text in zip(boxes, scores, texts):
            if isinstance(text, (list, tuple)):
                text = " ".join(str(item) for item in text)
            bbox = clamp_box([float(value) for value in box], image.width, image.height)
            if bbox is None:
                continue
            variant = variant_for(str(text), classes)
            if not variant:
                continue
            variant = paper_variant_by_color(image, bbox, variant, classes)
            objects.append(
                {
                    "category": variant.split("/", 1)[0],
                    "variant": variant,
                    "bbox": bbox,
                    "visible": True,
                    "visible_ratio": 1.0,
                    "score": round(float(score), 4),
                    "source_label": str(text),
                }
            )
        # 같은 클래스의 거의 같은 박스는 하나만.
        objects.sort(key=lambda item: item["score"], reverse=True)
        kept = []
        for item in objects:
            if any(iou(item["bbox"], other["bbox"]) > 0.75 for other in kept):  # 클래스가 달라도 같은 물체
                continue
            kept.append(item)
        kept.sort(key=lambda item: (item["bbox"][1], item["bbox"][0]))
        return kept


def yolo_variant(name: str, classes: list[str]) -> str:
    """YOLO 클래스 이름 → detector variant. 직접 학습한 모델이면 이름이 이미 variant 와 같다."""
    raw = (name or "").strip()
    if raw in classes:
        return raw
    low = raw.lower()
    choices = [
        (("april tag", "tag"), "tag/30"),
        (("recycling bin", "bin", "trash"), "bin/can"),
        (("carton", "milk", "paper", "book"), "paper/choco_emong_190ml"),
        (("bottle", "plastic"), "pet/monster_ball_soda_220ml"),
        (("crushed",), "can/crushed_coca_cola_250ml"),
        (("can", "cup", "aluminum"), "can/coca_cola_250ml"),
        (("box", "cardboard", "suitcase"), "obstacle/cardboard_box"),
    ]
    for words, variant in choices:
        if any(word in low for word in words) and variant in classes:
            return variant
    return ""  # 모르는 클래스 (person·bus 등) 는 틀린 박스를 만들지 않는다. 직접 학습한 모델은 이름이 variant 와 같다.


def dedupe_objects(objects: list[dict]) -> list[dict]:
    objects.sort(key=lambda item: item.get("score", 0.0), reverse=True)
    kept: list[dict] = []
    for item in objects:
        if any(iou(item["bbox"], other["bbox"]) > 0.75 for other in kept):  # 클래스가 달라도 같은 물체
            continue
        kept.append(item)
    kept.sort(key=lambda item: (item["bbox"][1], item["bbox"][0]))
    return kept


def box_area(bbox: list[float]) -> float:
    return max(0.0, bbox[2] - bbox[0]) * max(0.0, bbox[3] - bbox[1])


def contains_box(outer: list[float], inner: list[float]) -> bool:
    """outer 가 inner 를 거의 다 감싸는가 (inner 면적의 80% 이상, outer 가 더 큼)."""
    x0, y0 = max(outer[0], inner[0]), max(outer[1], inner[1])
    x1, y1 = min(outer[2], inner[2]), min(outer[3], inner[3])
    inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    inner_area, outer_area = box_area(inner), box_area(outer)
    if inner_area <= 0 or outer_area <= inner_area * 1.05:
        return False
    return inter / inner_area >= 0.8


def filter_objects(objects: list[dict], exclude: str = "", nested: bool = True,
                   include: str = "") -> list[dict]:
    """포함/제외 목록 (variant/category/source_label 부분 문자열) 과 박스 안 박스 규칙을 적용한다.

    - include: 쉼표/세미콜론 구분. 값이 있으면 여기에 걸리는 객체만 남긴다.
      예: "can, cardboard"  (우리가 라벨할 대상만 처리)
    - exclude: 쉼표/세미콜론 구분. 여기에 걸리는 객체는 버린다. 예: "round box, person"
    - nested:  큰 박스가 작은 박스를 감싸면 큰 박스를 버리고 안쪽 박스만 남긴다.
    """
    def haystack_of(obj: dict) -> str:
        return " ".join(
            str(obj.get(key, "")) for key in ("variant", "category", "source_label")
        ).lower()

    include_tokens = [token.strip().lower() for token in re.split(r"[,;]", include or "") if token.strip()]
    if include_tokens:
        objects = [obj for obj in objects if any(token in haystack_of(obj) for token in include_tokens)]

    tokens = [token.strip().lower() for token in re.split(r"[,;]", exclude or "") if token.strip()]
    if tokens:
        objects = [obj for obj in objects if not any(token in haystack_of(obj) for token in tokens)]
    if nested:
        kept = []
        for obj in sorted(objects, key=lambda item: box_area(item["bbox"])):
            # 지금 박스가 이미 남긴 더 작은 박스를 감싸면 (바깥 박스) 버린다.
            if any(contains_box(obj["bbox"], other["bbox"]) for other in kept):
                continue
            kept.append(obj)
        objects = kept
    objects.sort(key=lambda item: (item["bbox"][1], item["bbox"][0]))
    return objects


def on_gripper(bbox: list[float], width: int, height: int) -> bool:
    """D435 그립퍼 손가락 오탐: 박스의 60% 이상이 그립퍼 영역 안이고 화면 아래 끝에 붙어 있다.
    (DINO 가 손가락을 cardboard box·recycling bin 으로 잡는다. 진짜 물체는 그립퍼 아래 끝까지 오지 않는다)"""
    gx0, gy0, gx1, gy1 = GRIPPER_BOX[0] * width, GRIPPER_BOX[1] * height, GRIPPER_BOX[2] * width, GRIPPER_BOX[3] * height
    inter = max(0.0, min(bbox[2], gx1) - max(bbox[0], gx0)) * max(0.0, min(bbox[3], gy1) - max(bbox[1], gy0))
    return box_area(bbox) > 0 and inter / box_area(bbox) >= 0.6 and bbox[3] >= 0.95 * height


def resolve_yolo_model(name: str | None) -> str:
    """bare 이름(yolo11n.pt)이면 artifacts/models/yolo/ 의 같은 이름을 먼저 쓴다."""
    raw = (name or DEFAULT_YOLO_MODEL).strip()
    path = Path(raw).expanduser()
    if path.is_absolute() or len(path.parts) > 1:
        return str(path)
    candidate = WS / "artifacts" / "models" / "yolo" / path.name
    return str(candidate) if candidate.exists() else raw


class YoloLabeler:
    """Ultralytics YOLO 지연 로딩 (COCO pretrained 또는 직접 학습한 .pt/.onnx)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.model = None
        self.name = ""
        self.error = ""

    def load(self, model_name: str | None):
        name = resolve_yolo_model(model_name)
        if self.model is not None and self.name == name:
            return
        from ultralytics import YOLO
        self.model = YOLO(name)
        self.name = name
        self.error = ""

    def detect(self, image: Image.Image, model_name: str | None, conf: float, classes: list[str]) -> tuple[list[dict], str]:
        with self.lock:
            try:
                self.load(model_name)
                results = self.model.predict(
                    source=image, conf=max(0.01, min(0.99, float(conf))), verbose=False
                )
            except Exception as error:
                self.error = str(error)
                raise
            objects: list[dict] = []
            for result in results:
                names = getattr(result, "names", {}) or {}
                boxes = getattr(result, "boxes", None)
                if boxes is None:
                    continue
                for box in boxes:
                    bbox = clamp_box(box.xyxy[0].tolist(), image.width, image.height)
                    if bbox is None:
                        continue
                    cls_id = int(box.cls[0].item()) if hasattr(box.cls[0], "item") else int(box.cls[0])
                    score = float(box.conf[0].item()) if hasattr(box.conf[0], "item") else float(box.conf[0])
                    raw = names.get(cls_id, str(cls_id)) if isinstance(names, dict) else str(cls_id)
                    variant = yolo_variant(str(raw), classes)
                    if not variant:
                        continue
                    variant = paper_variant_by_color(image, bbox, variant, classes)
                    objects.append(
                        {
                            "category": variant.split("/", 1)[0],
                            "variant": variant,
                            "bbox": bbox,
                            "visible": True,
                            "visible_ratio": 1.0,
                            "score": round(score, 4),
                            "source_label": str(raw),
                        }
                    )
            try:
                import torch
                device = "cuda" if torch.cuda.is_available() else "cpu"
            except Exception:
                device = "yolo"
            return dedupe_objects(objects), device


class OurDetector:
    """artifacts/models/detector/<버전> (ml/detector/train.py 로 학습) — 우리 13 variant 를 바로 낸다."""

    def __init__(self):
        self.models: dict[str, srf_detector.Detector] = {}
        self.lock = threading.Lock()
        self.error = ""

    def detect(self, image: Image.Image, name: str, conf: float, classes: list[str]) -> tuple[list[dict], str]:
        names = srf_detector.list_models()
        name = name if name in names else (names[-1] if names else "")
        if not name:
            raise RuntimeError(f"검출기 모델이 없다: {srf_detector.MODELS_ROOT}/<버전>/detector.onnx")
        with self.lock:
            try:
                if name not in self.models:
                    self.models[name] = srf_detector.Detector(srf_detector.MODELS_ROOT / name)
                model = self.models[name]
            except Exception as error:
                self.error = str(error)
                raise
            model.threshold = max(0.01, min(0.99, float(conf)))
            found = json.loads(model.answer(image))
        objects = []
        for item in found:
            variant = f"{item['category']}/{item['label']}"
            bbox = clamp_box([v / 1000.0 * (image.width if i % 2 == 0 else image.height)
                              for i, v in enumerate(item["bbox"])], image.width, image.height)
            if bbox is None or variant not in classes:
                continue
            objects.append({"category": item["category"], "variant": variant, "bbox": bbox, "visible": True,
                            "visible_ratio": 1.0, "source_label": variant})
        return objects, f"{name} {model.provider}"


class SamRefiner:
    """SAM2 가 있으면 SAM2, 없으면 segment-anything(SAM1) 로 선택 박스를 다듬는다."""

    def __init__(self):
        self.lock = threading.Lock()
        self.predictor = None
        self.kind = ""
        self.checkpoint = ""
        self.error = ""

    @staticmethod
    def available() -> str:
        try:
            import sam2  # noqa: F401
            return "sam2"
        except Exception:
            pass
        try:
            import segment_anything  # noqa: F401
            return "sam"
        except Exception:
            return ""

    @staticmethod
    def checkpoint_path(kind: str) -> str:
        if kind == "sam2":
            return os.environ.get("SAM2_CHECKPOINT") or str(WS / "artifacts" / "models" / "sam2" / "sam2.1_hiera_tiny.pt")
        return os.environ.get("SAM_CHECKPOINT") or str(WS / "artifacts" / "models" / "sam" / "sam_vit_b_01ec64.pth")

    def configured(self) -> bool:
        """설치뿐 아니라 체크포인트 경로까지 있는가 (UI 버튼 활성화 조건)."""
        kind = self.available()
        if not kind:
            return False
        return Path(self.checkpoint_path(kind)).exists()

    def load(self):
        kind = self.available()
        if not kind:
            raise RuntimeError(
                "SAM2/SAM이 설치되어 있지 않다. `./data-maker/labeler/setting-venv.sh --with-sam2` 또는 "
                "`--with-sam` 으로 설치하고 체크포인트 경로를 지정한다."
            )
        if self.predictor is not None and self.kind == kind:
            return
        import torch
        device = "cuda" if torch.cuda.is_available() else "cpu"
        if kind == "sam2":
            checkpoint = self.checkpoint_path(kind)
            if not Path(checkpoint).exists():
                raise RuntimeError(
                    "SAM2_CHECKPOINT 가 없다. 예: "
                    "SAM2_CHECKPOINT=artifacts/models/sam2/sam2.1_hiera_tiny.pt"
                )
            from sam2.build_sam import build_sam2
            from sam2.sam2_image_predictor import SAM2ImagePredictor
            config = os.environ.get("SAM2_CONFIG", "configs/sam2.1/sam2.1_hiera_t.yaml")
            model = build_sam2(config, checkpoint, device=device)
            self.predictor = SAM2ImagePredictor(model)
        else:
            checkpoint = self.checkpoint_path(kind)
            if not Path(checkpoint).exists():
                raise RuntimeError(
                    "SAM_CHECKPOINT 가 없다. 예: "
                    "SAM_CHECKPOINT=artifacts/models/sam/sam_vit_b_01ec64.pth"
                )
            from segment_anything import SamPredictor, sam_model_registry
            model_type = os.environ.get("SAM_MODEL_TYPE", "vit_b")
            model = sam_model_registry[model_type](checkpoint=checkpoint).to(device)
            self.predictor = SamPredictor(model)
        self.kind = kind
        self.checkpoint = checkpoint
        self.error = ""

    def refine(self, image: Image.Image, bbox: list[float]) -> tuple[list[float], float, dict | None, list | None]:
        import numpy as np
        with self.lock:
            try:
                self.load()
                self.predictor.set_image(np.asarray(image.convert("RGB")).copy())
                masks, scores, _ = self.predictor.predict(
                    box=np.asarray(bbox, dtype=np.float32), multimask_output=False
                )
            except Exception as error:
                self.error = str(error)
                raise
            mask = masks[0]
            ys, xs = np.where(mask)
            if len(xs) == 0:
                raise RuntimeError("SAM 마스크가 비었다")
            refined = clamp_box(
                [float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1)],
                image.width,
                image.height,
            )
            if refined is None:
                raise RuntimeError("SAM 마스크가 너무 작다")
            return refined, float(scores[0] if len(scores) else 0.0), mask_axis(mask), mask_polygon(mask)

    def polygons(self, image: Image.Image, objects: list[dict]) -> None:
        """자동 라벨 박스마다 SAM 마스크로 윤곽 (polygon) 과 마스크에 맞춘 박스를 채운다 — 영상 인코딩은 한 번만. 실패한 박스는 그대로 둔다."""
        import numpy as np
        with self.lock:
            self.load()
            self.predictor.set_image(np.asarray(image.convert("RGB")).copy())
            for obj in objects:
                if str(obj.get("variant", "")) == "obstacle/gripper":
                    continue
                try:
                    masks, _, _ = self.predictor.predict(box=np.asarray(obj["bbox"], dtype=np.float32), multimask_output=False)
                except Exception as error:  # noqa: BLE001 - 한 박스 실패로 전체를 버리지 않는다
                    self.error = str(error)
                    continue
                mask = masks[0]
                ys, xs = np.where(mask)
                polygon = mask_polygon(mask) if len(xs) else None
                if not polygon:
                    continue
                box = clamp_box([float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1)], image.width, image.height)
                if box is not None:
                    obj["bbox"] = box
                obj["polygon"] = polygon


class LabelerModels:
    def __init__(self):
        self.dino = AutoLabeler()
        self.yolo = YoloLabeler()
        self.ours = OurDetector()
        self.sam = SamRefiner()

    def health(self) -> dict:
        return {
            "grounding-dino": {
                "loaded": self.dino.loaded,
                "device": self.dino.device,
                "model": MODEL_NAME,
                "error": self.dino.error,
            },
            "yolo": {
                "loaded": self.yolo.model is not None,
                "model": self.yolo.name or DEFAULT_YOLO_MODEL,
                "error": self.yolo.error,
            },
            "detector": {
                "models": srf_detector.list_models(),
                "loaded": list(self.ours.models),
                "error": self.ours.error,
            },
            "sam": {
                "available": self.sam.available(),
                "configured": self.sam.configured(),
                "loaded": self.sam.predictor is not None,
                "kind": self.sam.kind,
                "checkpoint": self.sam.checkpoint or (
                    self.sam.checkpoint_path(self.sam.available()) if self.sam.available() else ""),
                "error": self.sam.error,
            },
        }


class LabelerServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, root: Path):
        super().__init__(address, Handler)
        self.root = root
        self.classes = load_classes()
        self.prompt = DEFAULT_PROMPT
        self.include = DEFAULT_INCLUDE
        self.exclude = DEFAULT_EXCLUDE
        self.gripper_detect = DEFAULT_GRIPPER_DETECT
        self.models = LabelerModels()
        self.labels_lock = threading.Lock()


class Handler(BaseHTTPRequestHandler):
    server: LabelerServer

    def log_message(self, fmt, *args):
        if args and str(args[0]).startswith("4"):
            super().log_message(fmt, *args)

    def _send_json(self, payload, status=200):
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _send_bytes(self, data: bytes, content_type: str, status=200):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _query(self, name, default=""):
        values = parse_qs(urlparse(self.path).query).get(name)
        return values[0] if values else default

    def _body(self):
        length = int(self.headers.get("Content-Length", "0") or 0)
        raw = self.rfile.read(length) if length > 0 else b"{}"
        return json.loads(raw.decode("utf-8") or "{}")

    def do_GET(self):
        try:
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                self._send_bytes(HTML_FILE.read_bytes(), "text/html; charset=utf-8")
            elif path == "/api/health":
                self._send_json(
                    {
                        "ok": True,
                        "root": str(self.server.root),
                        "classes": self.server.classes,
                        "prompt": self.server.prompt,
                        "include": self.server.include,
                        "exclude": self.server.exclude,
                        "gripper_detect": self.server.gripper_detect,
                        "matcha_green_ratio": MATCHA_GREEN_RATIO,
                        "model": MODEL_NAME,
                        "model_loaded": self.server.models.dino.loaded,
                        "backends": self.server.models.health(),
                    }
                )
            elif path == "/api/sessions":
                root = resolve_root(self._query("root") or str(self.server.root))
                self._send_json(list_sessions(root))
            elif path == "/api/importable":
                root = resolve_root(self._query("root") or str(self.server.root))
                self._send_json(list_sessions(root, root / ENGINES_NAME))
            elif path == "/api/export-info":
                root = resolve_root(self._query("root") or str(self.server.root))
                self._send_json(export_info(root))
            elif path == "/api/session":
                root = resolve_root(self._query("root") or str(self.server.root))
                session = resolve_session(root, self._query("path"))
                info = session_info(root, session)
                info["classes"] = self.server.classes
                info["prompt"] = self.server.prompt
                self._send_json(info)
            elif path == "/api/image":
                root = resolve_root(self._query("root") or str(self.server.root))
                session = resolve_session(root, self._query("session"))
                rel = self._query("path")
                file = resolve_rel(session, rel)
                content_type = mimetypes.guess_type(file.name)[0] or "application/octet-stream"
                self._send_bytes(file.read_bytes(), content_type)
            elif path == "/api/labels":
                root = resolve_root(self._query("root") or str(self.server.root))
                session = resolve_session(root, self._query("path"))
                self._send_json({"ok": True, "labels": read_labels(session / "labels.jsonl")})
            elif path == "/favicon.ico":
                self.send_response(204)
                self.end_headers()
            else:
                self._send_json({"ok": False, "error": "not found"}, 404)
        except Exception as error:
            traceback.print_exc()
            self._send_json({"ok": False, "error": str(error)}, 400)

    def do_POST(self):
        try:
            path = urlparse(self.path).path
            body = self._body()
            if path == "/api/restore":  # 원본으로 복구: images=[키…] 또는 all=true
                root = resolve_root(body.get("root") or str(self.server.root))
                session = resolve_session(root, body.get("session"))
                images = None if body.get("all") else [str(k) for k in body.get("images") or []]
                if images is not None and not images:
                    raise ValueError("복구할 사진이 없다 (images 또는 all)")
                with self.server.labels_lock:
                    self._send_json(restore_labels(root, session, images))
            elif path == "/api/label":
                root = resolve_root(body.get("root") or str(self.server.root))
                session = resolve_session(root, body.get("session"))
                image_key = body.get("image")
                image_path = resolve_rel(session, image_key)
                with Image.open(image_path) as image:
                    width, height = image.size
                objects = normalize_objects(body.get("objects", []), self.server.classes, width, height)
                labels_path = session / "labels.jsonl"
                with self.server.labels_lock:
                    labels = read_labels(labels_path)
                    key = Path(image_key).as_posix()
                    # UI 가 모르는 시뮬 필드(direction)는 저장 전 라벨에서 같은 박스(IoU≥0.5) 것을 붙여 준다.
                    previous = (labels.get(key) or {}).get("objects", []) if isinstance(labels.get(key), dict) else []
                    for obj in objects:
                        best_iou, best = 0.0, None
                        for prev in previous:
                            if not isinstance(prev, dict) or not prev.get("bbox"):
                                continue
                            value = iou(obj["bbox"], prev["bbox"])
                            if value > best_iou:
                                best_iou, best = value, prev
                        if best is not None and best_iou >= 0.5:
                            # UI 가 모르는 시뮬 필드(방향·3D 자세)는 저장 전 라벨에서 같은 박스(IoU≥0.5) 것을 붙여 준다.
                            for field in ("direction", "world", "yaw", "roll", "camera_xyz"):
                                if field not in obj and field in best:
                                    obj[field] = best[field]
                            # 박스(장애물)의 axis_deg 는 standing 이라 UI 가 null 로 보낸다 → 같은 종류이면 되살린다.
                            if obj.get("axis_deg") is None and best.get("axis_deg") is not None and best.get("variant") == obj.get("variant"):
                                obj["axis_deg"] = best["axis_deg"]
                    # 시뮬레이터 세션의 markers·camera·robot 같은 추가 필드는 사람이 저장해도 보존한다.
                    entry = dict(labels.get(key, {}))
                    entry.update({
                        "image": key,
                        "width": width,
                        "height": height,
                        "objects": objects,
                        # labeler = 사람이 검수함, auto = 자동 결과 그대로 (학습은 둘 다 읽는다)
                        "source": "labeler" if body.get("reviewed", True) else "auto",
                        # 사람이 손으로 고쳤다 (Enter 전이라도) — 전체 자동이 덮어쓰지 않는다
                    })
                    if body.get("edited"):
                        entry["edited"] = True
                    labels[key] = entry
                    write_labels(labels_path, labels)
                    # 저장한 행을 면(faces)까지 붙여서 돌려준다 — 클라이언트가 상태를 덮어써도 오버레이가 유지된다.
                    if isinstance(entry.get("camera"), dict):
                        for obj in entry.get("objects", []):
                            markers = face_markers(entry["camera"], obj)
                            if markers:
                                obj["faces"] = markers
                self._send_json({"ok": True, "width": width, "height": height, "count": len(objects), "label": entry})
            elif path == "/api/import":
                root = resolve_root(body.get("root") or str(self.server.root))
                self._send_json(import_session(root, str(body.get("source") or ""), str(body.get("name") or "")))
            elif path == "/api/export":
                root = resolve_root(body.get("root") or str(self.server.root))
                with self.server.labels_lock:  # 저장 중인 labels.jsonl 을 읽지 않게
                    self._send_json(export_dataset(
                        root, body.get("sessions") or [], str(body.get("name") or "").strip(),
                        bool(body.get("include_auto"))))
            elif path == "/api/review":
                # 이미 라벨이 있는 사진들을 한꺼번에 검수 완료(source=labeler)로 바꾼다. 박스는 건드리지 않는다.
                root = resolve_root(body.get("root") or str(self.server.root))
                session = resolve_session(root, body.get("session"))
                images = [Path(str(item)).as_posix() for item in body.get("images", []) if item]
                labels_path = session / "labels.jsonl"
                with self.server.labels_lock:
                    labels = read_labels(labels_path)
                    changed = 0
                    for image in images:
                        row = labels.get(image)
                        if row is not None and row.get("source") != "labeler":
                            row["source"] = "labeler"
                            changed += 1
                    if changed:
                        write_labels(labels_path, labels)
                self._send_json({"ok": True, "changed": changed})
            elif path == "/api/autolabel":
                root = resolve_root(body.get("root") or str(self.server.root))
                session = resolve_session(root, body.get("session"))
                image_key = body.get("image")
                image_path = resolve_rel(session, image_key)
                backend = str(body.get("backend") or "grounding-dino").strip().lower()
                prompt = body.get("prompt") or self.server.prompt
                box_threshold = float(body.get("box_threshold", 0.3))
                text_threshold = float(body.get("text_threshold", 0.25))
                yolo_model = body.get("yolo_model") or DEFAULT_YOLO_MODEL
                conf = float(body.get("conf", box_threshold))
                include = str(body.get("include", self.server.include) or "")
                exclude = str(body.get("exclude", self.server.exclude) or "")
                nested = bool(body.get("nested", True))
                gripper_detect = bool(body.get("gripper_detect", self.server.gripper_detect))
                is_gripper_camera = "/rs_color/" in Path(image_key).as_posix()
                started = time.time()
                with Image.open(image_path) as image:
                    rgb = image.convert("RGB")
                    width, height = image.size
                    if backend == "detector":
                        objects, device = self.server.models.ours.detect(
                            rgb, str(body.get("detector_model") or ""), conf, self.server.classes)
                    elif backend == "yolo":
                        objects, device = self.server.models.yolo.detect(rgb, yolo_model, conf, self.server.classes)
                    elif backend in ("grounding-dino", "dino", "grounding_dino"):
                        objects, device = self.server.models.dino.detect(
                            rgb, prompt, box_threshold, text_threshold, self.server.classes
                        )
                        backend = "grounding-dino"
                    else:
                        raise ValueError(f"모르는 자동 라벨 backend: {backend} (grounding-dino|yolo|detector)")
                    found = objects
                    objects = filter_objects(objects, exclude, nested, include)
                    if is_gripper_camera:
                        objects = [obj for obj in objects if not on_gripper(obj["bbox"], width, height)]
                    # 필터에 걸린 것도 돌려준다 — UI 가 회색으로 보여 주고, 사람이 골라 쓰거나 포함 목록에 넣는다 (저장은 안 한다)
                    # 남은 박스와 거의 같은 자리(IoU>0.5)면 같은 물체의 중복이라 회색으로도 안 보인다
                    dropped = [obj for obj in found if not any(obj is kept or iou(obj["bbox"], kept["bbox"]) > 0.5
                                                               for kept in objects)]
                    if body.get("polygon", True) and objects and self.server.models.sam.configured():  # 자동 라벨도 윤곽까지 (SAM 이 없으면 박스만 — 자동 라벨 전체가 실패하지 않게) — 박스마다 SAM 마스크 (사용자 2026-12-10: "사각형으로만 나온다")
                        self.server.models.sam.polygons(rgb, objects)
                    if gripper_detect and is_gripper_camera and not any(
                        str(obj.get("variant", "")) == "obstacle/gripper" for obj in objects
                    ):
                        x0, y0, x1, y1 = GRIPPER_BOX
                        objects.append(
                            {
                                "category": "obstacle",
                                "variant": "obstacle/gripper",
                                "bbox": [round(x0 * width, 1), round(y0 * height, 1),
                                         round(x1 * width, 1), round(y1 * height, 1)],
                                "visible": True,
                                "visible_ratio": 1.0,
                                "score": 1.0,
                                "source_label": "gripper",
                            }
                        )
                self._send_json(
                    {
                        "ok": True,
                        "objects": objects,
                        "dropped": dropped,
                        "width": width,
                        "height": height,
                        "elapsed_ms": round((time.time() - started) * 1000.0),
                        "device": device,
                        "backend": backend,
                    }
                )
            elif path == "/api/refine":
                root = resolve_root(body.get("root") or str(self.server.root))
                session = resolve_session(root, body.get("session"))
                image_key = body.get("image")
                image_path = resolve_rel(session, image_key)
                bbox = body.get("bbox")
                if not isinstance(bbox, list) or len(bbox) != 4:
                    raise ValueError("bbox [x0,y0,x1,y1] 가 필요하다")
                started = time.time()
                with Image.open(image_path) as image:
                    rgb = image.convert("RGB")
                    refined, score, axis, polygon = self.server.models.sam.refine(rgb, [float(v) for v in bbox])
                    width, height = image.size
                self._send_json(
                    {
                        "ok": True,
                        "bbox": refined,
                        "score": round(float(score), 4),
                        "width": width,
                        "height": height,
                        "kind": self.server.models.sam.kind,
                        **(axis or {}),  # lying·axis_deg·elongation (마스크 PCA). 없으면 UI 가 방향을 건드리지 않는다
                        "polygon": polygon,  # 마스크 바깥 윤곽 [[x,y],...] 원본 px (없으면 null)
                        "elapsed_ms": round((time.time() - started) * 1000.0),
                    }
                )
            else:
                self._send_json({"ok": False, "error": "not found"}, 404)
        except Exception as error:
            traceback.print_exc()
            self._send_json({"ok": False, "error": str(error)}, 500)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=7860)
    parser.add_argument("--root", default=str(DEFAULT_ROOT), help="data-maker 세션들이 있는 폴더")
    parser.add_argument("--yolo-model", default=DEFAULT_YOLO_MODEL,
                        help="YOLO 기본 모델 (이름 또는 .pt/.onnx 경로)")
    parser.add_argument("--sam2-checkpoint", default="", help="SAM2 체크포인트 경로 (또는 SAM2_CHECKPOINT)")
    parser.add_argument("--sam2-config", default="", help="SAM2 config (기본 configs/sam2.1/sam2.1_hiera_t.yaml)")
    parser.add_argument("--sam-checkpoint", default="", help="SAM1 체크포인트 경로 (또는 SAM_CHECKPOINT)")
    args = parser.parse_args()
    if args.sam2_checkpoint:
        os.environ["SAM2_CHECKPOINT"] = args.sam2_checkpoint
    if args.sam2_config:
        os.environ["SAM2_CONFIG"] = args.sam2_config
    if args.sam_checkpoint:
        os.environ["SAM_CHECKPOINT"] = args.sam_checkpoint
    root = resolve_root(args.root)
    server = LabelerServer((args.host, args.port), root)
    server.models.yolo.name = args.yolo_model
    print(f"[labeler] http://{args.host}:{args.port}/")
    print(f"[labeler] data root: {root}")
    print(f"[labeler] classes: {len(server.classes)}")
    print(f"[labeler] backends: Grounding DINO ({MODEL_NAME}), YOLO ({args.yolo_model}), "
          f"SAM ({server.models.sam.available() or '없음'})")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
