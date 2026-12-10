#!/usr/bin/env python3
"""우리 검출 데이터셋 (labels.jsonl — ml/detector 와 같은 것) → Ultralytics YOLO-seg 형식 (클래스 + 다각형 0~1).

  ml/.venv/bin/python ml/yolo-seg/convert.py --data artifacts/datasets/data-maker/sim_v4 --out artifacts/datasets/yolo-seg/sim_v4

클래스 · 거르기 (보이는 비율) 는 ml/detector/train.py 것을 그대로 쓴다 (yolo-obb/convert.py 와 같다).
다각형: 물체의 "polygon" (시뮬레이터 dataset.cpp 가 쓰는 보이는 윤곽, 원본 픽셀). 없으면 (실기 라벨 · 회수통 · 태그) bbox 네 꼭짓점.
이미지는 복사하지 않고 심볼릭 링크로 둔다. 결과: <out>/images|labels/{train,val,test}/ · <out>/data.yaml
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "detector"))
import train as det  # noqa: E402  (ml/detector/train.py)


def polygon(points, box, width, height):
    """points: [[x,y],...] 원본 픽셀 또는 None → 다각형 (0~1, x y 번갈아). 점이 3 개 미만이면 bbox 네 꼭짓점"""
    if not points or len(points) < 3:
        x0, y0, x1, y1 = box
        points = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return [min(1.0, max(0.0, v)) for x, y in points for v in (x / width, y / height)]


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
                rows.append((det.CLASSES.index(o["variant"]), polygon(o.get("polygon"), o["bbox"], width, height)))
        for m in lab.get("markers", []):  # 회수통 · 태그 (ml/detector 와 같은 거르기) — 윤곽이 없어 bbox
            prefix, _, rest = m["name"].partition("_")
            name = det.MARKER_CLASS.get(prefix, "") + rest
            if prefix in det.MARKER_CLASS and name in det.CLASSES and m.get("in_view") and m.get("bbox") and m["visible_ratio"] >= det.MIN_RATIO:
                x0, y0, x1, y1 = m["bbox"]
                if x1 - x0 >= det.MIN_PIXELS and y1 - y0 >= det.MIN_PIXELS:
                    rows.append((det.CLASSES.index(name), polygon(None, m["bbox"], width, height)))
        image = (src / lab["image"]).resolve()
        stem = f"{count:06d}"
        link = images / (stem + image.suffix)
        if link.is_symlink() or link.exists():
            link.unlink()
        link.symlink_to(image)
        (labels / (stem + ".txt")).write_text("".join(f"{c} " + " ".join(f"{v:.5f}" for v in p) + "\n" for c, p in rows))
        count += 1
    return count


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", type=Path, required=True, help="train/val/test 를 가진 데이터셋 폴더")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    for split in ("train", "val", "test"):
        print(f"[yolo-seg] {split}: {convert_split(args.data / split, args.out, split)} 장", flush=True)
    names = "\n".join(f"  {i}: \"{n}\"" for i, n in enumerate(det.CLASSES))
    (args.out / "data.yaml").write_text(f"path: {args.out.resolve()}\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n{names}\n")
    print(f"[yolo-seg] {args.out / 'data.yaml'}", flush=True)


if __name__ == "__main__":
    main()
