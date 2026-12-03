#!/usr/bin/env python3
"""data-maker labeler — Grounding DINO 자동 라벨 + 손으로 bbox 수정.

  ./data-maker/run-labeler.sh
  → http://127.0.0.1:7860/

- data-maker 세션 폴더(artifacts/data-maker/session_...)를 고르면 rs_color/pi_color 사진을 읽는다.
- 처음 보는 사진은 Grounding DINO(transformers)가 bbox를 자동으로 잡고, 사람이 박스를 고치고 클래스를 바꾼다.
- 저장: <세션>/labels.jsonl  (ml/detector/train.py 가 그대로 읽는 형식)
    {"image":"01_forward/rs_color/0001.jpg","width":640,"height":480,
     "objects":[{"category":"can","variant":"can/coca_cola_250ml","bbox":[x0,y0,x1,y1],
                 "visible":true,"visible_ratio":1.0,"score":0.42}]}

모델은 처음 자동 라벨 때 내려받는다 (IDEA-Research/grounding-dino-tiny, 약 700MB).
M1/MPS 가 있으면 MPS, 없으면 CPU. 브라우저는 표준 라이브러리 http.server 로만 띄운다.
"""
from __future__ import annotations

import argparse
import ast
import json
import mimetypes
import os
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from PIL import Image

HERE = Path(__file__).resolve()
WS = HERE.parents[2]  # srf-recycling-ws
DEFAULT_ROOT = WS / "artifacts" / "data-maker"
DETECTOR_TRAIN = WS / "ml" / "detector" / "train.py"
HTML_FILE = HERE.parent / "index.html"

MODEL_NAME = "IDEA-Research/grounding-dino-tiny"
DEFAULT_PROMPT = (
    "aluminum can. crushed aluminum can. plastic bottle. milk carton. "
    "cardboard box. recycling bin. april tag."
)
CLASSES_FALLBACK = [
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


def resolve_session(root: Path, text: str | None) -> Path:
    if not text:
        raise ValueError("세션 경로가 없다")
    path = Path(text).expanduser()
    if not path.is_absolute():
        candidate = root / path
        path = candidate if candidate.exists() else (Path.cwd() / path)
    path = path.resolve()
    if not path.is_dir():
        raise ValueError(f"세션 폴더가 아니다: {path}")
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
    return {
        "ok": True,
        "root": str(root),
        "path": str(path),
        "name": path.name,
        "phases": phases,
        "images": images,
        "labels": labels,
    }


def list_sessions(root: Path) -> dict:
    sessions = []
    if root.is_dir():
        for path in root.iterdir():
            if not path.is_dir():
                continue
            if not ((path / "session.json").exists() or (path / "frames.jsonl").exists()):
                continue
            images = sum(
                1
                for phase in path.iterdir()
                if phase.is_dir()
                for camera in ("rs_color", "pi_color")
                for item in (phase / camera).glob("*")
                if item.suffix.lower() in IMAGE_SUFFIXES
            ) if path.is_dir() else 0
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
        out.append(
            {
                "category": variant.split("/", 1)[0],
                "variant": variant,
                "bbox": bbox,
                "visible": bool(item.get("visible", True)),
                "visible_ratio": float(item.get("visible_ratio", 1.0) or 1.0),
                **({"score": round(float(item["score"]), 4)} if isinstance(item.get("score"), (int, float)) else {}),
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
        (("milk carton", "carton", "milk", "paper"), "paper/choco_emong_190ml"),
        (("plastic bottle", "bottle", "plastic"), "pet/monster_ball_soda_220ml"),
        (("crushed",), "can/crushed_coca_cola_250ml"),
        (("aluminum can", "can", "aluminum"), "can/coca_cola_250ml"),
        (("cardboard box", "cardboard", "box"), "obstacle/cardboard_box"),
    ]
    for words, variant in choices:
        if any(word in text for word in words) and variant in classes:
            return variant
    return classes[0] if classes else ""


class AutoLabeler:
    """Grounding DINO 지연 로딩 + 직렬 추론 (MPS 우선, 실패하면 CPU)."""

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
        device = "mps" if torch.backends.mps.is_available() else "cpu"
        try:
            self.model.to(device)
            self.device = device
        except Exception:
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
            except Exception:
                if self.device == "cpu":
                    raise
                # MPS에서 지원하지 않는 op가 있으면 CPU로 한 번 더.
                self.model.to("cpu")
                self.device = "cpu"
                try:
                    return self._run(image, prompt, box_threshold, text_threshold, classes, "cpu"), "cpu"
                finally:
                    self.model.to("mps")
                    self.device = "mps"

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
            objects.append(
                {
                    "category": variant.split("/", 1)[0],
                    "variant": variant,
                    "bbox": bbox,
                    "visible": True,
                    "visible_ratio": 1.0,
                    "score": round(float(score), 4),
                }
            )
        # 같은 클래스의 거의 같은 박스는 하나만.
        objects.sort(key=lambda item: item["score"], reverse=True)
        kept = []
        for item in objects:
            if any(
                item["variant"] == other["variant"] and iou(item["bbox"], other["bbox"]) > 0.75
                for other in kept
            ):
                continue
            kept.append(item)
        kept.sort(key=lambda item: (item["bbox"][1], item["bbox"][0]))
        return kept


class LabelerServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, root: Path):
        super().__init__(address, Handler)
        self.root = root
        self.classes = load_classes()
        self.prompt = DEFAULT_PROMPT
        self.auto = AutoLabeler()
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
                        "model": MODEL_NAME,
                        "model_loaded": self.server.auto.loaded,
                    }
                )
            elif path == "/api/sessions":
                root = resolve_root(self._query("root") or str(self.server.root))
                self._send_json(list_sessions(root))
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
            if path == "/api/label":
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
                    labels[Path(image_key).as_posix()] = {
                        "image": Path(image_key).as_posix(),
                        "width": width,
                        "height": height,
                        "objects": objects,
                        "source": "labeler",
                    }
                    write_labels(labels_path, labels)
                self._send_json({"ok": True, "width": width, "height": height, "count": len(objects)})
            elif path == "/api/autolabel":
                root = resolve_root(body.get("root") or str(self.server.root))
                session = resolve_session(root, body.get("session"))
                image_key = body.get("image")
                image_path = resolve_rel(session, image_key)
                prompt = body.get("prompt") or self.server.prompt
                box_threshold = float(body.get("box_threshold", 0.3))
                text_threshold = float(body.get("text_threshold", 0.25))
                started = time.time()
                with Image.open(image_path) as image:
                    objects, device = self.server.auto.detect(
                        image.convert("RGB"), prompt, box_threshold, text_threshold, self.server.classes
                    )
                    width, height = image.size
                self._send_json(
                    {
                        "ok": True,
                        "objects": objects,
                        "width": width,
                        "height": height,
                        "elapsed_ms": round((time.time() - started) * 1000.0),
                        "device": device,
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
    args = parser.parse_args()
    root = resolve_root(args.root)
    server = LabelerServer((args.host, args.port), root)
    print(f"[labeler] http://{args.host}:{args.port}/")
    print(f"[labeler] data root: {root}")
    print(f"[labeler] classes: {len(server.classes)}  model: {MODEL_NAME} (첫 자동 라벨 때 로딩)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
