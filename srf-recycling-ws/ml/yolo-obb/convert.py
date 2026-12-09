#!/usr/bin/env python3
"""우리 검출 데이터셋 (labels.jsonl — ml/detector 와 같은 것) → Ultralytics YOLO-OBB 형식.

  ml/.venv/bin/python ml/yolo-obb/convert.py --data artifacts/datasets/data-maker/sim_v3 --out artifacts/datasets/yolo-obb/sim_v3

클래스 · 거르기 (보이는 비율) · 누운 물품 긴 축 각도는 ml/detector/train.py 것을 그대로 쓴다 (CLASSES · load_rows · image_axis).
회전 상자: 서 있는 것 · 회수통 · 태그 · 각도가 없는 것은 똑바른 상자. 누운 것은 긴 축 θ 로 돈 직사각형 —
  그 외접 똑바른 상자가 라벨 bbox 가 되게 길이 L · 폭 w 를 푼다 (45° 가까이는 풀 수 없어 폭 = 길이 x ASPECT 로 둔다).
이미지는 복사하지 않고 심볼릭 링크로 둔다. 결과: <out>/images|labels/{train,val,test}/ · <out>/data.yaml
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "detector"))
import train as det  # noqa: E402  (ml/detector/train.py)

ASPECT = 0.45  # 풀 수 없을 때 폭 / 길이 (캔 · 페트 · 종이팩 누운 모양쯤)


def obb(box, width, height, angle):
    """box: (x0, y0, x1, y1) 픽셀, angle: 긴 축 (화면 x 축에서 아래로 +, 픽셀 기준) 또는 None → 네 꼭짓점 (0~1)"""
    x0, y0, x1, y1 = box
    if angle is None:
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    else:
        w, h = x1 - x0, y1 - y0
        c, s = abs(math.cos(angle)), abs(math.sin(angle))
        det_ = c * c - s * s
        length = width_ = None
        if abs(det_) > 0.3:
            length, width_ = (c * w - s * h) / det_, (c * h - s * w) / det_
        if not length or length <= 0 or width_ <= 0 or width_ > 1.05 * length:
            length = max(w / (c + ASPECT * s), h / (s + ASPECT * c))
            width_ = ASPECT * length
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        ux, uy = math.cos(angle) * length / 2, math.sin(angle) * length / 2
        vx, vy = -math.sin(angle) * width_ / 2, math.cos(angle) * width_ / 2
        corners = [(cx + ux + vx, cy + uy + vy), (cx - ux + vx, cy - uy + vy), (cx - ux - vx, cy - uy - vy), (cx + ux - vx, cy + uy - vy)]
    return [min(1.0, max(0.0, v)) for x, y in corners for v in (x / width, y / height)]


def convert_split(src: Path, out: Path, split: str) -> int:
    images, labels = out / "images" / split, out / "labels" / split
    images.mkdir(parents=True, exist_ok=True)
    labels.mkdir(parents=True, exist_ok=True)
    count = 0
    for line in (src / "labels.jsonl").open():
        lab = json.loads(line)
        width, height = lab["width"], lab["height"]
        rows = []
        for o in lab["objects"]:
            if o["visible"] and o["bbox"] and o["visible_ratio"] >= det.MIN_RATIO and o["variant"] in det.CLASSES:
                a = det.image_axis(lab, o)  # 검출기 입력 (W x H) 기준 → 원본 픽셀 기준으로
                if a is not None:
                    a = math.atan2(math.sin(a) * height / det.H, math.cos(a) * width / det.W)
                rows.append((det.CLASSES.index(o["variant"]), obb(o["bbox"], width, height, a)))
        for m in lab.get("markers", []):  # 회수통 · 태그 (ml/detector 와 같은 거르기)
            prefix, _, rest = m["name"].partition("_")
            name = det.MARKER_CLASS.get(prefix, "") + rest
            if prefix in det.MARKER_CLASS and name in det.CLASSES and m.get("in_view") and m.get("bbox") and m["visible_ratio"] >= det.MIN_RATIO:
                x0, y0, x1, y1 = m["bbox"]
                if x1 - x0 >= det.MIN_PIXELS and y1 - y0 >= det.MIN_PIXELS:
                    rows.append((det.CLASSES.index(name), obb(m["bbox"], width, height, None)))
        image = (src / lab["image"]).resolve()
        stem = f"{count:06d}"
        link = images / (stem + image.suffix)
        if link.is_symlink() or link.exists():
            link.unlink()
        link.symlink_to(image)
        (labels / (stem + ".txt")).write_text("".join(f"{c} " + " ".join(f"{v:.6f}" for v in p) + "\n" for c, p in rows))
        count += 1
    return count


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", type=Path, required=True, help="train/val/test 를 가진 데이터셋 폴더")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    for split in ("train", "val", "test"):
        print(f"[yolo-obb] {split}: {convert_split(args.data / split, args.out, split)} 장", flush=True)
    names = "\n".join(f"  {i}: \"{n}\"" for i, n in enumerate(det.CLASSES))
    (args.out / "data.yaml").write_text(f"path: {args.out.resolve()}\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n{names}\n")
    print(f"[yolo-obb] {args.out / 'data.yaml'}", flush=True)


if __name__ == "__main__":
    main()
