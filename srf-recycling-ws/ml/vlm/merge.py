#!/usr/bin/env python3
"""학습이 끝난 LoRA adapter 를 베이스 모델에 합쳐 RUN/merged 로 저장한다 (merged 만 지웠을 때 다시 만든다).

  ml/.venv/bin/python ml/vlm/merge.py artifacts/ml/vlm/runs/v9 [--device cpu]
"""
import argparse
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parent))
import smol  # noqa: E402
from peft import PeftModel  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("run", type=Path)
parser.add_argument("--device", default="cpu")
args = parser.parse_args()
processor, net = smol.load(smol.BASE_MODEL, args.device)
net = PeftModel.from_pretrained(net, args.run / "adapter")
merged = net.merge_and_unload()
merged.save_pretrained(args.run / "merged")
processor.save_pretrained(args.run / "merged")
print(f"[merge] → {args.run / 'merged'}")
