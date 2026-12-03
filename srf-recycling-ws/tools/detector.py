"""물체 검출기 (ml/detector 의 CenterNet 식, ONNX CPU) — detect_server.py 와 vlm_server.py 가 같이 쓴다."""
import base64
import io
import json
import math
import os
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]


def image_from(payload):
    raw = base64.b64decode(payload["image_b64"])
    encoding = str(payload.get("encoding", "jpeg")).lower()
    if encoding in ("jpeg", "jpg", "png"):
        return Image.open(io.BytesIO(raw)).convert("RGB")
    array = np.frombuffer(raw, dtype=np.uint8).reshape(int(payload["height"]), int(payload["width"]), 3)
    return Image.fromarray(array[:, :, ::-1] if encoding == "bgr8" else array, "RGB")


class Detector:
    """ml/detector/train.py 가 만든 CenterNet 식 검출기 (ONNX, CPU). 이미지 한 장 → 물체 목록 JSON 글자 ([{"category","label","bbox"(0~1000)}])."""

    def __init__(self, folder, threshold=0.4):
        import onnxruntime as ort
        meta = json.loads((Path(folder) / "classes.json").read_text())
        self.classes, self.width, self.height = meta["classes"], int(meta["width"]), int(meta["height"])
        self.threshold = threshold
        options = ort.SessionOptions()
        options.intra_op_num_threads = int(os.environ.get("SRF_RECYCLING_WS_DETECTOR_THREADS", "2"))  # 기본은 전 코어를 써서 2 Hz 요청에도 CPU 가 가득 찬다
        options.inter_op_num_threads = 1
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")  # 일이 없을 때 스레드가 돌며 기다리지 않는다
        self.session = ort.InferenceSession(str(Path(folder) / "detector.onnx"), sess_options=options, providers=["CPUExecutionProvider"])
        self.name = Path(folder).name

    def answer(self, image):
        x = np.asarray(image.resize((self.width, self.height), Image.BILINEAR), dtype=np.float32).transpose(2, 0, 1)[None] / 255.0
        heat, size, offset = (t[0] for t in self.session.run(None, {"image": x}))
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
            found.append({"category": category, "label": label, "bbox": [int(math.floor(v * 1000 + 0.5)) for v in box]})
        found.sort(key=lambda o: o["bbox"][0])
        return json.dumps(found, separators=(",", ":"))


def find_detector():
    """artifacts/models/detector 아래 가장 최근 폴더 (SRF_RECYCLING_WS_DETECTOR=0 이면 끈다, ..._DETECTOR_DIR 로 지정)."""
    if os.environ.get("SRF_RECYCLING_WS_DETECTOR", "1") == "0":
        return None
    explicit = os.environ.get("SRF_RECYCLING_WS_DETECTOR_DIR")
    if explicit:
        return Detector(explicit)
    root = ROOT / "artifacts" / "models" / "detector"
    folders = sorted((d for d in root.glob("*/") if (d / "detector.onnx").exists()), key=lambda d: d.stat().st_mtime, reverse=True) if root.exists() else []
    return Detector(folders[0]) if folders else None


