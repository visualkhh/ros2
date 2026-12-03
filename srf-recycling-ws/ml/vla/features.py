#!/usr/bin/env python3
"""얼린 VLM 으로 스텝마다 "장면 이해 벡터"를 미리 계산해 둔다 (학습은 작은 헤드만 → CPU 로 빠르다).

  ml/.venv/bin/python ml/vla/features.py DEMOS --vlm artifacts/ml/vlm/runs/v1/merged

회차 폴더마다 features.npz: vlm[N,576] (RGB + 지시 → 마지막 토큰 hidden), depth[N,768] (32×24 깊이 격자).
VLM 은 ml/vlm 에서 선별장 물체로 미세조정한 것 (물체를 이미 안다). 이미 계산한 회차는 건너뛴다.
"""
import argparse
import os
import time
from pathlib import Path

import data
import numpy as np
import smol
import torch


@torch.inference_mode()
def vlm_feature(processor, net, image, instruction):
    inputs = smol.encode(processor, image, instruction)
    inputs = inputs.to(next(net.parameters()).device)
    out = net.model(**inputs, use_cache=False)
    return out.last_hidden_state[0, -1].float().cpu().numpy()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("demos")
    parser.add_argument("--vlm", default=smol.BASE_MODEL)
    parser.add_argument("--device", default="auto", help="auto | cpu | cuda | mps")
    parser.add_argument("--limit", type=int, default=0, help="회차 N 개만")
    parser.add_argument("--reverse", action="store_true", help="뒤쪽 회차부터 (앞에서 오는 다른 프로세스와 중간에서 만난다)")
    parser.add_argument("--shard", default="0/1", help="K/N: 회차 번호 % N == K 인 것만 (프로세스를 나눠 돌릴 때)")
    args = parser.parse_args()
    device = smol.resolve_device(args.device)
    vlm_id = str(Path(args.vlm).resolve()) if Path(args.vlm).exists() else args.vlm
    print(f"[features] device={smol.describe_device(device)} vlm={vlm_id}", flush=True)
    processor, net = smol.load(args.vlm, device)
    net.eval()
    eps = data.episodes(args.demos)
    if args.limit:
        eps = eps[: args.limit]
    shard_k, shard_n = (int(x) for x in args.shard.split("/"))
    order = list(enumerate(eps, 1))
    if args.reverse:
        order.reverse()
    started, done = time.time(), 0
    for n, (d, meta, steps) in order:
        if n % shard_n != shard_k:
            continue
        missing = [s for s in steps if not (d / s["rgb"]).exists() or not (d / s["depth"]).exists()]
        if missing:
            print(f"[features] {meta['episode']} 건너뜀: 관측 파일 {len(missing)}개 누락", flush=True)
            continue
        out = d / "features.npz"
        if out.exists():
            try:
                with np.load(out) as old:
                    same = "vlm_model" in old and str(old["vlm_model"]) == vlm_id
            except Exception:
                same = False
                if time.time() - out.stat().st_mtime < 300:  # 다른 프로세스가 지금 쓰는 중이다 (건드리지 않는다)
                    continue
            if same:
                continue
            # VLM이 바뀌었거나 예전 파일이라 출처를 모른다 → 다시 계산한다.
            print(f"[features] {meta['episode']} VLM 변경/출처 없음 → 다시 계산", flush=True)
            out.unlink()
        vlm = np.stack([vlm_feature(processor, net, smol.open_image(d / s["rgb"]), meta["instruction"]) for s in steps])
        depth = np.stack([data.depth_grid(d / s["depth"]) for s in steps]).astype(np.float32)
        tmp = out.with_name("features.tmp.npz")  # 쓰다 만 파일을 다른 프로세스가 읽지 않게 다 쓴 뒤 이름을 바꾼다
        np.savez_compressed(tmp, vlm=vlm.astype(np.float32), depth=depth, vlm_model=np.array(vlm_id))
        os.replace(tmp, out)
        done += len(steps)
        print(f"[features] {n}/{len(eps)} {meta['episode']} ({(time.time() - started) / done:.2f}s/스텝)", flush=True)


if __name__ == "__main__":
    main()
