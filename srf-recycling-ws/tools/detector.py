"""물체 검출기 (ml/detector 의 CenterNet 식, ONNX CPU) — detect_server.py 와 vlm_server.py 가 같이 쓴다."""
import base64
import io
import json
import time
import math
import os
import threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import sys

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.append(str(ROOT / "ml" / "common"))
import devices  # noqa: E402  (ml/common/devices.py: cuda → gpu → cpu 폴백)


def image_from(payload, raw=None):
    """payload: encoding·width·height (+ image_b64). raw: 이미 바이트면 base64 를 풀지 않는다 (multipart)"""
    if raw is None:
        raw = base64.b64decode(payload["image_b64"])
    encoding = str(payload.get("encoding", "jpeg")).lower()
    if encoding in ("jpeg", "jpg", "png"):
        return Image.open(io.BytesIO(raw)).convert("RGB")
    array = np.frombuffer(raw, dtype=np.uint8).reshape(int(payload["height"]), int(payload["width"]), 3)
    return Image.fromarray(array[:, :, ::-1] if encoding == "bgr8" else array, "RGB")


class Detector:
    """ml/detector/train.py 가 만든 CenterNet 식 검출기 (ONNX, CPU). 이미지 한 장 → 물체 목록 JSON 글자 ([{"category","label","bbox"(0~1000)}])."""

    def __init__(self, folder, threshold=0.4, device=None):
        import onnxruntime as ort
        meta = json.loads((Path(folder) / "classes.json").read_text())
        self.classes, self.width, self.height = meta["classes"], int(meta["width"]), int(meta["height"])
        self.format = meta.get("format", "centernet")  # "yolo-obb": ml/yolo-obb/train.py 의 best.onnx (출력 1×(4+클래스+1)×N: cx·cy·w·h 픽셀, 점수, 회전 rad)
        self.threshold = threshold
        # 기본은 전 코어를 써서 2 Hz 요청에도 CPU 가 가득 찬다 → 스레드를 줄이고 일이 없을 때 스핀 대기를 끈다
        options = devices.session_options(int(os.environ.get("SRF_RECYCLING_WS_DETECTOR_THREADS", "2")), spin=False)
        options.inter_op_num_threads = 1
        # cuda → gpu(mps·rocm·directml) → cpu 순서로 쓴다 (SRF_RECYCLING_WS_AI_DEVICE=cuda|gpu|mps|cpu 로 지정). 모델이 작아 GPU 메모리는 수십 MB
        self.device = device or os.environ.get("SRF_RECYCLING_WS_AI_DEVICE", "auto")
        self._model_path = str(Path(folder) / "detector.onnx")
        self._options = options
        self._lock = threading.Lock()  # 세션 실행과 CPU 폴백 교체를 한 번에 하나만
        # 세션 실행은 늘 같은 스레드 하나에서 — HTTP 요청 스레드마다 돌리면 CUDA 가 스레드마다 cuBLAS 핸들을 새로 만들어 요청마다 ~100 ms 늦고, 쌓이면 할당 실패로 CPU 로 내려갔다 (2026-12-07)
        self._worker = ThreadPoolExecutor(max_workers=1)
        try:
            self.session = self._session(self.device)
        except Exception as error:  # 세션을 못 만들면 (CUDA 라이브러리·메모리 문제) CPU 로 내려간다
            if self.device == "cpu":
                raise
            print(f"[detector] {self.device} 세션 실패 → cpu: {error}", flush=True)
            self.device = "cpu"
            self.session = self._session("cpu")
        self.provider = self.session.get_providers()[0]
        self.name = Path(folder).name

    def _session(self, device):
        import onnxruntime as ort
        return ort.InferenceSession(self._model_path, sess_options=self._options, providers=devices.ort_providers(device))

    def _fallback_cpu(self, error):
        """CUDA 실행 중 에러 (예: cuBLAS 메모리 부족) → CPU 세션으로 바꾼다. 이미 CPU 면 아무것도 안 한다."""
        if self.provider == "CPUExecutionProvider":
            return
        print(f"[detector] {self.provider} 실행 실패 → cpu: {error}", flush=True)
        with self._lock:
            if self.provider == "CPUExecutionProvider":
                return
            self.session = self._session("cpu")
            self.device = "cpu"
            self.provider = self.session.get_providers()[0]

    def _run(self, x):
        try:
            with self._lock:
                outputs = [t[0] for t in self.session.run(None, {self.session.get_inputs()[0].name: x})]
        except Exception as error:
            self._fallback_cpu(error)
            with self._lock:
                outputs = [t[0] for t in self.session.run(None, {self.session.get_inputs()[0].name: x})]
        return outputs

    def answer(self, image):
        if self.format == "yolo-obb":
            return self._answer_obb(image)
        x = np.asarray(image.resize((self.width, self.height), Image.BILINEAR), dtype=np.float32).transpose(2, 0, 1)[None] / 255.0
        outputs = self._worker.submit(self._run, x).result()
        heat, size, offset = outputs[:3]
        angle = outputs[3] if len(outputs) > 3 else None  # r6~: 화면 속 긴 축 (cos 2θ, sin 2θ) — 누운 물품
        classes, gh, gw = heat.shape
        pad = np.pad(heat, ((0, 0), (1, 1), (1, 1)), constant_values=0.0)
        local_max = np.max([pad[:, dy:dy + gh, dx:dx + gw] for dy in range(3) for dx in range(3)], axis=0)
        peaks = np.where(heat >= local_max, heat, 0.0)
        flat = np.argsort(peaks.ravel())[::-1][:20]
        found = []
        for k in flat:
            score = float(peaks.ravel()[k])
            if score < self.threshold:
                break
            c, rem = divmod(int(k), gh * gw)
            iy, ix = divmod(rem, gw)
            w, h = float(size[0, iy, ix]), float(size[1, iy, ix])
            cx, cy = (ix + float(offset[0, iy, ix])) / gw, (iy + float(offset[1, iy, ix])) / gh
            box = [max(0.0, cx - w / 2), max(0.0, cy - h / 2), min(1.0, cx + w / 2), min(1.0, cy + h / 2)]
            category, label = self.classes[c].split("/", 1)
            item = {"category": category, "label": label, "bbox": [int(math.floor(v * 1000 + 0.5)) for v in box]}
            if angle is not None:
                # 학습 입력(W x H)에서 잰 각 → 원본 화면 비율로 (가로·세로 축척이 다르면 각도도 바뀐다)
                a = math.atan2(float(angle[1, iy, ix]), float(angle[0, iy, ix])) / 2
                du, dv = math.cos(a) / self.width * image.width, math.sin(a) / self.height * image.height
                item["angle"] = round(math.degrees(math.atan2(dv, du)), 1)  # 화면 x 축에서 (아래로 +)
                item["angle_confidence"] = round(min(1.0, math.hypot(float(angle[0, iy, ix]), float(angle[1, iy, ix]))), 2)
            found.append(item)
        found.sort(key=lambda o: o["bbox"][0])
        return json.dumps(found, separators=(",", ":"))

    def _answer_obb(self, image):
        """ultralytics 처럼 letterbox (비율 유지 + 회색 띠) → 회전 상자. 답은 CenterNet 과 같은 꼴: 바깥 bbox(0~1000) + 긴 축 각."""
        scale = min(self.width / image.width, self.height / image.height)
        w, h = round(image.width * scale), round(image.height * scale)
        left, top = (self.width - w) // 2, (self.height - h) // 2
        canvas = Image.new("RGB", (self.width, self.height), (114, 114, 114))
        canvas.paste(image.resize((w, h), Image.BILINEAR), (left, top))
        x = np.asarray(canvas, dtype=np.float32).transpose(2, 0, 1)[None] / 255.0
        out = self._worker.submit(self._run, x).result()[0].T  # (N, 4+C+1)
        scores = out[:, 4:-1]
        best, cls = scores.max(1), scores.argmax(1)
        keep = np.where(best >= self.threshold)[0]
        keep = keep[np.argsort(best[keep])[::-1]]
        found, taken = [], []
        for i in keep:
            cx, cy, bw, bh, r = (float(v) for v in (*out[i, :4], out[i, -1]))
            c, s = math.cos(r), math.sin(r)
            corners = [(cx + dx * c - dy * s, cy + dx * s + dy * c) for dx, dy in ((-bw / 2, -bh / 2), (bw / 2, -bh / 2), (bw / 2, bh / 2), (-bw / 2, bh / 2))]
            xs = [(px - left) / scale / image.width for px, _ in corners]
            ys = [(py - top) / scale / image.height for _, py in corners]
            box = [max(0.0, min(xs)), max(0.0, min(ys)), min(1.0, max(xs)), min(1.0, max(ys))]
            # shortcut: 같은 클래스끼리 바깥 bbox IoU 0.5 로 NMS (회전 IoU 아님) — 겹친 누운 병이 잘못 지워지면 회전 IoU 로
            if any(k == cls[i] and _iou(box, b) > 0.5 for k, b in taken):
                continue
            taken.append((cls[i], box))
            category, label = self.classes[int(cls[i])].split("/", 1)
            long_axis = r if bw >= bh else r + math.pi / 2  # 화면 x 축에서 (아래로 +), letterbox 는 비율을 지켜 각이 그대로다
            angle = (math.degrees(long_axis) + 90.0) % 180.0 - 90.0
            found.append({"category": category, "label": label, "bbox": [int(math.floor(v * 1000 + 0.5)) for v in box],
                          "angle": round(angle, 1), "angle_confidence": round(min(1.0, max(bw, bh) / max(1e-6, min(bw, bh)) - 1.0), 2)})
            if len(found) >= 20:
                break
        found.sort(key=lambda o: o["bbox"][0])
        return json.dumps(found, separators=(",", ":"))


def _iou(a, b):
    ix, iy = max(0.0, min(a[2], b[2]) - max(a[0], b[0])), max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / max(1e-9, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)


MODELS_ROOT = ROOT / "artifacts" / "models" / "detector"


def list_models():
    """artifacts/models/detector 아래 detector.onnx 를 가진 폴더 이름 (이름순)."""
    return sorted(d.name for d in MODELS_ROOT.iterdir() if (d / "detector.onnx").exists()) if MODELS_ROOT.exists() else []


def model_info(name):
    """/models 에 보여 줄 한 모델 정보 — classes.json (description · format · width · height · source) + test.txt (precision · recall …)."""
    folder = MODELS_ROOT / name
    meta = json.loads((folder / "classes.json").read_text(encoding="utf-8")) if (folder / "classes.json").exists() else {}
    metrics = {}
    if (folder / "test.txt").exists():
        for line in (folder / "test.txt").read_text(encoding="utf-8").splitlines():
            key, _, value = line.partition("=")
            if key and key != "classes":
                try:
                    metrics[key.strip()] = float(value)
                except ValueError:
                    pass
    fmt = meta.get("format", "centernet")
    classes = meta.get("classes", [])
    return {"name": name,
            "description": meta.get("description") or f"{fmt} · 입력 {meta.get('width')}x{meta.get('height')} · 클래스 {len(classes)}개",
            "format": fmt, "input": [meta.get("width"), meta.get("height")], "classes": classes,
            "metrics": metrics, "source": meta.get("source", ""),
            "updated": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime((folder / "detector.onnx").stat().st_mtime))}


def find_detector(device=None):
    """artifacts/models/detector 아래 가장 최근 폴더 (SRF_RECYCLING_WS_DETECTOR=0 이면 끈다, ..._DETECTOR_DIR 로 지정)."""
    if os.environ.get("SRF_RECYCLING_WS_DETECTOR", "1") == "0":
        return None
    explicit = os.environ.get("SRF_RECYCLING_WS_DETECTOR_DIR")
    if explicit:
        return Detector(explicit, device=device)
    root = ROOT / "artifacts" / "models" / "detector"
    folders = sorted((d for d in root.glob("*/") if (d / "detector.onnx").exists()), key=lambda d: d.stat().st_mtime, reverse=True) if root.exists() else []
    return Detector(folders[0], device=device) if folders else None


