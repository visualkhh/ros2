#!/usr/bin/env python3
"""YOLO-seg 추가 학습: 사전학습 yolo11*-seg (COCO) 에서 우리 클래스로 이어 학습하고, test 로 재고 ONNX 로 내보내 검출 서버 모델 폴더에 둔다.

  ml/.venv/bin/python ml/yolo-seg/train.py --data artifacts/datasets/yolo-seg/sim_v4/data.yaml --name sim_v4 [--model yolo11n-seg.pt]

결과: artifacts/ml/yolo-seg/runs/<name>/ (weights/best.pt · best.onnx · results.csv · 그림들)
      artifacts/models/detector/yolo_seg_<name>/ (detector.onnx · classes.json "format":"yolo-seg") — tools/detect_server.py /detect/yolo_seg_<name>
좌우 뒤집기는 끈다 (fliplr 0): 뒤집으면 AprilTag 무늬가 거울상이 되어 번호를 못 가린다 (ml/detector 와 같은 이유).
ONNX 입력은 --export-height x imgsz (기본 384x640): D435 640x360 이 거의 그대로 들어가 640x640 보다 계산이 ~40 % 적다 (letterbox 는 detector.py 가 한다).
"""
import argparse
import json
import os
import shutil
import sys
from pathlib import Path

from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ml" / "detector"))
import train as det  # noqa: E402  (ml/detector/train.py — 클래스 목록)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", type=Path, required=True, help="convert.py 가 만든 data.yaml")
    parser.add_argument("--name", required=True)
    parser.add_argument("--model", default="yolo11s-seg.pt", help="사전학습 가중치 (yolo11n-seg.pt 등, 없으면 ultralytics 가 받는다) 또는 이어 학습할 best.pt")
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--batch", type=int, default=-1, help="-1: GPU 메모리에 맞춰 자동 (기본 풀파워)")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--export-height", type=int, default=384, help="ONNX 입력 높이 (32 의 배수, 폭은 imgsz)")
    parser.add_argument("--workers", type=int, default=os.cpu_count() or 8, help="데이터 로더 프로세스 (기본 코어 전부)")
    parser.add_argument("--fraction", type=float, default=1.0, help="train 일부만 (빠른 확인용)")
    args = parser.parse_args()
    project = ROOT / "artifacts/ml/yolo-seg/runs"
    model = YOLO(args.model)
    model.train(data=str(args.data), epochs=args.epochs, batch=args.batch, imgsz=args.imgsz, workers=args.workers, device=0,
                project=str(project), name=args.name, exist_ok=True, fliplr=0.0, fraction=args.fraction, patience=10)
    best = YOLO(str(project / args.name / "weights/best.pt"))
    metrics = best.val(data=str(args.data), split="test", imgsz=args.imgsz, batch=args.batch if args.batch > 0 else 32, project=str(project), name=args.name + "_test", exist_ok=True)
    print(f"[yolo-seg] test box mAP50 {metrics.box.map50:.3f} · mask mAP50 {metrics.seg.map50:.3f} · mask mAP50-95 {metrics.seg.map:.3f}", flush=True)
    onnx = Path(best.export(format="onnx", imgsz=[args.export_height, args.imgsz]))
    out = ROOT / "artifacts/models/detector" / f"yolo_seg_{args.name}"
    out.mkdir(parents=True, exist_ok=True)
    shutil.copy2(onnx, out / "detector.onnx")
    (out / "classes.json").write_text(json.dumps({
        "classes": det.CLASSES, "width": args.imgsz, "height": args.export_height, "format": "yolo-seg",
        "description": f"YOLO-seg ({Path(args.model).stem}) · 윤곽 polygon + 긴 축 각 · 입력 {args.imgsz}x{args.export_height} · 클래스 {len(det.CLASSES)}개",
        "source": f"{onnx.relative_to(ROOT)} (test box mAP50 {metrics.box.map50:.3f} · mask mAP50 {metrics.seg.map50:.3f})"}, ensure_ascii=False))
    (out / "test.txt").write_text(f"box_map50={metrics.box.map50:.4f}\nmask_map50={metrics.seg.map50:.4f}\nmask_map={metrics.seg.map:.4f}\n")
    print(f"[yolo-seg] 모델 → {out}", flush=True)


if __name__ == "__main__":
    main()
