#!/usr/bin/env python3
"""YOLO-OBB 추가 학습: 사전학습 yolo11*-obb (DOTA) 에서 우리 클래스로 이어 학습하고, 끝나면 test 로 재고 ONNX 로 내보낸다.

  ml/.venv/bin/python ml/yolo-obb/train.py --data artifacts/datasets/yolo-obb/sim_v3/data.yaml --name sim_v3

결과: artifacts/ml/yolo-obb/runs/<name>/ (weights/best.pt · best.onnx · results.csv · 그림들)
좌우 뒤집기는 끈다 (fliplr 0): 뒤집으면 AprilTag 무늬가 거울상이 되어 번호를 못 가린다 (ml/detector 와 같은 이유).
"""
import argparse
import os
from pathlib import Path

import torch
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", type=Path, required=True, help="convert.py 가 만든 data.yaml")
    parser.add_argument("--name", required=True)
    parser.add_argument("--model", default="yolo11s-obb.pt", help="사전학습 가중치 (없으면 ultralytics 가 받는다) 또는 이어 학습할 best.pt")
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--batch", type=int, default=-1, help="-1: CUDA 에서 GPU 메모리에 맞춰 자동 (기본 풀파워). MPS · CPU 는 자동이 없어 16")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--workers", type=int, default=os.cpu_count() or 8, help="데이터 로더 프로세스 (기본 코어 전부)")
    parser.add_argument("--fraction", type=float, default=1.0, help="train 일부만 (빠른 확인용)")
    args = parser.parse_args()
    project = ROOT / "artifacts/ml/yolo-obb/runs"
    # 장치: CUDA → MPS (맥) → CPU. 오토배치는 CUDA 에서만 된다.
    device = 0 if torch.cuda.is_available() else "mps" if torch.backends.mps.is_available() else "cpu"
    if device != 0 and args.batch < 0:
        args.batch = 16
    print(f"[yolo-obb] device {device} · batch {args.batch}", flush=True)
    model = YOLO(args.model)
    model.train(data=str(args.data), epochs=args.epochs, batch=args.batch, imgsz=args.imgsz, workers=args.workers, device=device,
                project=str(project), name=args.name, exist_ok=True, fliplr=0.0, fraction=args.fraction, patience=10)
    best = YOLO(str(project / args.name / "weights/best.pt"))
    metrics = best.val(data=str(args.data), split="test", imgsz=args.imgsz, batch=args.batch if args.batch > 0 else 32, project=str(project), name=args.name + "_test", exist_ok=True)
    print(f"[yolo-obb] test mAP50 {metrics.box.map50:.3f} · mAP50-95 {metrics.box.map:.3f}", flush=True)
    print(f"[yolo-obb] onnx {best.export(format='onnx', imgsz=args.imgsz)}", flush=True)


if __name__ == "__main__":
    main()
