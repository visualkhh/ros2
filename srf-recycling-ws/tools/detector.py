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
        # "yolo-seg": ml/yolo-seg/train.py (출력 1×(4+클래스+32)×N: cx·cy·w·h 픽셀, 점수, 마스크 계수 · 1×32×H/4×W/4 프로토)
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
        if self.format == "yolo-seg":
            return json.dumps(self._answer_seg(image), separators=(",", ":"))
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

    def _letterbox(self, image):
        """ultralytics 처럼 letterbox (비율 유지 + 회색 띠) → 입력 텐서, 축척, 왼쪽·위 띠 (입력 px)"""
        scale = min(self.width / image.width, self.height / image.height)
        w, h = round(image.width * scale), round(image.height * scale)
        left, top = (self.width - w) // 2, (self.height - h) // 2
        canvas = Image.new("RGB", (self.width, self.height), (114, 114, 114))
        canvas.paste(image.resize((w, h), Image.BILINEAR), (left, top))
        return np.asarray(canvas, dtype=np.float32).transpose(2, 0, 1)[None] / 255.0, scale, left, top

    def _answer_obb(self, image):
        """letterbox → 회전 상자. 답은 CenterNet 과 같은 꼴: 바깥 bbox(0~1000) + 긴 축 각."""
        x, scale, left, top = self._letterbox(image)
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


    def _answer_seg(self, image):
        x, scale, left, top = self._letterbox(image)
        out, protos = self._worker.submit(self._run, x).result()[:2]
        return self._decode_seg(out, protos, image.width, image.height, scale, left, top)

    def _decode_seg(self, out, protos, width, height, scale, left, top):
        """YOLO-seg 출력 → [{"category","label","score","bbox"(0~1000),"polygon"[[x,y]](원본 px),"angle_deg","angle","angle_confidence"}].
        마스크는 상자 안 프로토 칸만 계수와 곱해 (프로토 해상도) 입력 px 로 키운 뒤 바깥 윤곽 → 점 40 개 이하로 줄인다."""
        import cv2
        nc = len(self.classes)
        out = out.T  # (N, 4+C+32)
        scores = out[:, 4:4 + nc]
        best, cls = scores.max(1), scores.argmax(1)
        keep = np.where(best >= self.threshold)[0]
        if not len(keep):
            return []
        xywh = out[keep, :4]
        rects = np.concatenate([xywh[:, :2] - xywh[:, 2:] / 2, xywh[:, 2:]], 1)
        picked = cv2.dnn.NMSBoxesBatched(rects.tolist(), best[keep].tolist(), cls[keep].tolist(), self.threshold, 0.5)  # 같은 클래스끼리 IoU 0.5, 점수 순
        picked = keep[np.asarray(picked, dtype=int).reshape(-1)[:20]]
        ph, pw = protos.shape[1:]
        cell = self.width / pw  # 프로토 한 칸 = 입력 4 px
        found = []
        for i in picked:
            cx, cy, bw, bh = (float(v) for v in out[i, :4])
            bx0, by0 = max(0.0, cx - bw / 2), max(0.0, cy - bh / 2)
            bx1, by1 = min(float(self.width), cx + bw / 2), min(float(self.height), cy + bh / 2)
            gx0, gy0 = int(bx0 / cell), int(by0 / cell)
            gx1, gy1 = min(pw, math.ceil(bx1 / cell)), min(ph, math.ceil(by1 / cell))
            if gx1 <= gx0 or gy1 <= gy0:
                continue
            logit = (out[i, 4 + nc:] @ protos[:, gy0:gy1, gx0:gx1].reshape(len(protos), -1)).reshape(gy1 - gy0, gx1 - gx0)
            up = cv2.resize(logit, (round((gx1 - gx0) * cell), round((gy1 - gy0) * cell)), interpolation=cv2.INTER_LINEAR)
            ox, oy = gx0 * cell, gy0 * cell  # up 의 (0,0) = 입력 px
            ix0, iy0 = int(bx0 - ox), int(by0 - oy)
            mask = (up[iy0:max(iy0, math.ceil(by1 - oy)), ix0:max(ix0, math.ceil(bx1 - ox))] > 0).astype(np.uint8)  # 상자 밖은 자른다 (ultralytics 와 같다)
            contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
            category, label = self.classes[int(cls[i])].split("/", 1)
            box = [max(0.0, (bx0 - left) / scale / width), max(0.0, (by0 - top) / scale / height),
                   min(1.0, (bx1 - left) / scale / width), min(1.0, (by1 - top) / scale / height)]
            item = {"category": category, "label": label, "score": round(float(best[i]), 3),
                    "bbox": [int(math.floor(v * 1000 + 0.5)) for v in box], "polygon": None}
            if contours:
                contour = max(contours, key=cv2.contourArea)
                eps = max(1.0, 0.005 * cv2.arcLength(contour, True))
                poly = cv2.approxPolyDP(contour, eps, True)
                while len(poly) > 40:
                    eps *= 1.5
                    poly = cv2.approxPolyDP(contour, eps, True)
                pts = (poly.reshape(-1, 2).astype(np.float32) + (ox + ix0 - left, oy + iy0 - top)) / scale  # → 원본 px
                pts = np.clip(pts, 0, (width - 1, height - 1)).astype(np.float32)  # minAreaRect 는 float32
                item["polygon"] = np.rint(pts).astype(int).tolist()
                if len(pts) >= 3:
                    corners = cv2.boxPoints(cv2.minAreaRect(pts))
                    e1, e2 = corners[1] - corners[0], corners[2] - corners[1]
                    long, short = (e1, e2) if np.hypot(*e1) >= np.hypot(*e2) else (e2, e1)
                    angle = (math.degrees(math.atan2(float(long[1]), float(long[0]))) + 90.0) % 180.0 - 90.0  # 화면 x 축에서 (아래로 +), 긴 축
                    item["angle_deg"] = item["angle"] = round(angle, 1)  # "angle" · "angle_confidence": 엔진이 읽는 이름 (yolo-obb 와 같은 뜻)
                    item["angle_confidence"] = round(min(1.0, float(np.hypot(*long)) / max(1e-6, float(np.hypot(*short))) - 1.0), 2)
            found.append(item)
        found.sort(key=lambda o: o["bbox"][0])
        return found


def _iou(a, b):
    ix, iy = max(0.0, min(a[2], b[2]) - max(a[0], b[0])), max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / max(1e-9, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)


MODELS_ROOT = ROOT / "artifacts" / "models" / "detector"


def list_models():
    """artifacts/models/detector 아래 detector.onnx 를 가진 폴더 이름 (이름순)."""
    return sorted(d.name for d in MODELS_ROOT.iterdir() if (d / "detector.onnx").exists()) if MODELS_ROOT.exists() else []


# /models 의 "api": 호출하는 쪽이 코드로 읽는 요청 · 응답 명세 (형식마다 물체 필드가 다르다)
_REQUEST = {
    "method": "POST", "path": "/detect/{model}",
    "content_types": ["multipart/form-data (info: JSON 글자, image: 영상 바이트)", "application/json (info 필드 + image_b64)"],
    "fields": [
        {"name": "image", "type": "bytes", "required": True, "description": "영상 바이트 (multipart). JSON 이면 image_b64 (base64 글자)"},
        {"name": "encoding", "type": "string", "required": False, "default": "jpeg", "enum": ["jpeg", "jpg", "png", "rgb8", "bgr8"], "description": "영상 형식. rgb8 · bgr8 이면 width · height 필요"},
        {"name": "width", "type": "int", "required": False, "description": "raw (rgb8 · bgr8) 영상 가로 픽셀"},
        {"name": "height", "type": "int", "required": False, "description": "raw (rgb8 · bgr8) 영상 세로 픽셀"},
        {"name": "hfov_deg", "type": "number", "required": False, "description": "카메라 수평 화각 (°) — 주면 AprilTag pose 를 낸다"},
        {"name": "tag_size", "type": "number", "required": False, "description": "AprilTag 검은 테두리 한 변 (m) — hfov_deg 와 같이"},
        {"name": "meta", "type": "any", "required": False, "description": "그대로 돌려준다 (요청 짝 맞추기)"},
        # depth (선택, tools/depth3d.py): 주면 서버가 depth 를 color 에 맞춰 물체마다 depth3d 를 낸다. depth 를 주고 스펙이 모자라면 400
        {"name": "depth", "type": "bytes", "required": False, "units": "mm (uint16, 0 = 없음)",
         "description": "multipart 부분 \"depth\": 16 비트 1 채널 PNG, raw depth (depth_camera 크기) 또는 depth_aligned 면 color 크기. JSON 이면 depth_b64"},
        {"name": "color_camera", "type": "object {width,height,fx,fy,cx,cy}", "required": False, "units": "px",
         "description": "color 영상 내부값 (영상 크기와 같아야 한다). depth 를 주면 필요"},
        {"name": "depth_camera", "type": "object {width,height,fx,fy,cx,cy}", "required": False, "units": "px",
         "description": "depth 영상 내부값. depth 를 주면 필요 (depth_aligned 면 안 줘도 된다)"},
        {"name": "color_from_depth", "type": "object {t:number[3], r:number[9] | number[4]}", "required": False, "units": "t m",
         "description": "p_color = R·p_depth + t (둘 다 광학 좌표: x 오른쪽 · y 아래 · z 앞). r = 3x3 행 우선 9 개 또는 사원수 [x,y,z,w]. depth 를 주면 필요 (depth_aligned 면 안 줘도 된다)"},
        {"name": "depth_aligned", "type": "bool", "required": False, "default": False, "description": "true 면 depth 가 이미 color 에 맞춰져 있다 — 정렬을 건너뛴다"},
        {"name": "camera_pose", "type": "object {t:number[3], r:number[9] | number[4], floor_z?:number}", "required": False, "units": "t · floor_z m",
         "description": "base_link ← color 광학 (p_base = R·p_color + t). floor_z = base_link 에서 바닥 높이 (기본 0). 주면 depth3d.base (바닥 위 높이 · 긴 축 yaw · 누움) 도 낸다"},
    ],
}
_OBJECT = [
    {"name": "category", "type": "string", "description": "can · pet · paper · obstacle · bin · tag …"},
    {"name": "label", "type": "string", "description": "세부 클래스 (예: coca_cola_250ml)"},
    {"name": "bbox", "type": "int[4]", "description": "[x0, y0, x1, y1] 영상 크기를 0~1000 으로 (축 정렬 상자)"},
    {"name": "depth3d", "type": "object | 없음", "description": "요청에 depth 가 있을 때만. 윤곽 (없으면 bbox) 안 depth 의 중앙값 ±8 cm 점 (배경 · 바닥 번짐 빼고) 으로 잰 3D — 보이는 면이라 중심은 실제보다 카메라 쪽",
     "fields": [
         {"name": "valid_ratio", "type": "number", "description": "0~1 — 윤곽 (bbox) 안 픽셀 중 depth 가 있는 몫"},
         {"name": "points", "type": "int", "description": "남은 점 수 (10 개보다 적으면 아래 값 없음)"},
         {"name": "depth_m", "type": "number", "description": "color 광학 z 중앙값 (m)"},
         {"name": "optical", "type": "object {center:number[3], size:number[3]}", "description": "color 광학 좌표 (x 오른쪽 · y 아래 · z 앞, m): 중심 (중앙값), 주축마다 폭 (2~98 백분위, 긴 것부터)"},
         {"name": "base", "type": "object {center:number[3], size:number[3], top:number, yaw_deg:number, lying:bool}",
          "description": "camera_pose 를 줬을 때만 (base_link, m): size = [바닥 위 긴 축 · 짧은 축 · 높이], top = 바닥 위 윗면 높이, yaw_deg = 바닥 위 긴 축 (base x 에서, -90~90), lying = 긴 축 > 높이"},
         {"name": "polygon", "type": "int[][2]", "description": "yolo-seg 만: 남은 점의 바깥 윤곽 (원본 영상 픽셀, 40 점 이하) — 고친 윤곽"},
         {"name": "implausible", "type": "bool", "description": "물품 (can · pet · paper) 크기가 말이 안 되게 크거나 작다 (가장 긴 쪽 2 cm 미만 · 20/35/25 cm 넘음) — 버리지 않고 표시만"},
     ]},
]
_OBJECT_BY_FORMAT = {
    "centernet": [],
    "yolo-obb": [
        {"name": "angle", "type": "number", "description": "화면 속 긴 축 각도 (°, -90~90, 화면 x 축에서 아래로 +)"},
        {"name": "angle_confidence", "type": "number", "description": "0~1 — 길쭉할수록 크다 (둥근 것은 각도가 뜻이 없다)"},
    ],
    "yolo-seg": [
        {"name": "score", "type": "number", "description": "검출 점수 0~1"},
        {"name": "polygon", "type": "int[][2] | null", "description": "물체 윤곽 (원본 영상 픽셀 [x, y], 바깥 테두리 · 40 점 이하)"},
        {"name": "angle_deg", "type": "number", "description": "윤곽의 최소 회전 상자 긴 축 각도 (°, -90~90, 화면 x 축에서 아래로 +)"},
        {"name": "angle", "type": "number", "description": "angle_deg 와 같다 (yolo-obb 와 같은 이름)"},
        {"name": "angle_confidence", "type": "number", "description": "0~1 — 길쭉할수록 크다"},
    ],
}
_RESPONSE = [
    {"name": "ok", "type": "bool"}, {"name": "model", "type": "string"},
    {"name": "objects", "type": "object[]", "description": "물체마다 아래 object 필드"},
    {"name": "tags", "type": "object[]", "description": "AprilTag [{id, center, bbox(0~1000), pose?{t, n}}]"},
    {"name": "meta", "type": "any", "description": "요청의 meta 그대로"},
    {"name": "error", "type": "string", "description": "ok=false 일 때"},
]


def api_spec(fmt):
    return {"request": _REQUEST, "response": _RESPONSE, "object": _OBJECT + _OBJECT_BY_FORMAT.get(fmt, [])}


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
            "metrics": metrics, "source": meta.get("source", ""), "api": api_spec(fmt),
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


