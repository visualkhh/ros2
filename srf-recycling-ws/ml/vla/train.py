#!/usr/bin/env python3
"""VLA 행동 헤드 학습 (CPU). features.py 로 미리 계산한 VLM·깊이 특징 + 로봇 상태 → 앞으로 2초 행동 청크.

  ml/.venv/bin/python ml/vla/train.py DEMOS --out artifacts/ml/vla/runs/v1

- 출력: 스텝마다 9개 (v, w, j1-4, 그리퍼, 부저, arm_speed) × CHUNK. 연속값은 smooth L1, 부저는 BCE.
- 회차 단위로 검증 10% 를 뗀다 (같은 회차의 비슷한 프레임이 양쪽에 섞이지 않게).
- 보고서: <out>/metrics.csv, report.html (ml/vlm 과 같은 형식), 가장 좋은 검증 손실의 head.pt.
"""
import argparse
import atexit
import json
import time
import zlib
from pathlib import Path

import data
import numpy as np
import report
import smol
import torch
from torch import nn

N_ACT = len(data.ACTION_NAMES)


class _Help(argparse.RawDescriptionHelpFormatter, argparse.ArgumentDefaultsHelpFormatter):
    pass


class Head(nn.Module):
    # ponytail: 깊이는 32×24 격자를 MLP 로. 대상 주변 정밀도가 모자라면 작은 CNN·대상 중심 크롭으로.
    def __init__(self, vlm_dim=576, state_dim=len(data.STATE_NAMES), depth_dim=768, hidden=384, n_act=None):
        super().__init__()
        self.n_act = int(n_act or N_ACT)
        self.depth = nn.Sequential(nn.Linear(depth_dim, 128), nn.SiLU())
        width = vlm_dim + state_dim + 128
        self.net = nn.Sequential(nn.LayerNorm(width), nn.Linear(width, hidden), nn.SiLU(), nn.Dropout(0.1),
                                 nn.Linear(hidden, hidden), nn.SiLU(), nn.Linear(hidden, data.CHUNK * self.n_act))

    def forward(self, vlm, state, depth):
        x = torch.cat([vlm, state, self.depth(depth)], dim=-1)
        return self.net(x).reshape(-1, data.CHUNK, self.n_act)  # 정규화된 값 (부저는 logit)


def load_arrays(demos):
    rows = {"vlm": [], "state": [], "depth": [], "target": [], "mask": [], "episode": []}
    vlm_models = set()
    for d, meta, steps in data.episodes(demos):
        f = d / "features.npz"
        if not f.exists():
            continue
        z = np.load(f)
        if "vlm_model" in z:
            vlm_models.add(str(z["vlm_model"]))
        target, mask = data.chunks(steps)
        rows["vlm"].append(z["vlm"])
        rows["depth"].append(z["depth"])
        rows["state"].append(np.stack([data.state_vector(s["state"]) for s in steps]))
        rows["target"].append(target)
        rows["mask"].append(mask)
        rows["episode"] += [meta["episode"]] * len(steps)
    if not rows["vlm"]:
        raise SystemExit("features.npz 가 없다 — features.py 를 먼저 돌린다")
    if len(vlm_models) > 1:
        raise SystemExit(f"features.npz 가 여러 VLM 으로 만들어졌다: {sorted(vlm_models)} — features.py 를 다시 돌린다")
    arrays = {k: torch.from_numpy(np.concatenate(v)) for k, v in rows.items() if k != "episode"}
    return arrays, rows["episode"], next(iter(vlm_models), None)


def loss_fn(pred, target, mask):
    # 0-6: v,w,j1-4,gripper / 7: buzzer(logit) / 8: arm_speed
    # 바퀴 속도 v·w 는 가끔만 크게 나오는 값(접근·정렬 구간)이라 평균으로 쏠려 "거의 안 움직인다"가 되기 쉽다 → 무게 6
    weights = pred.new_tensor([6.0, 6.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    cont = (nn.functional.smooth_l1_loss(pred[..., :7], target[..., :7], reduction="none") * weights).sum(-1) / weights.sum()
    speed = nn.functional.smooth_l1_loss(pred[..., 8], target[..., 8], reduction="none")
    buzz = nn.functional.binary_cross_entropy_with_logits(pred[..., 7], target[..., 7], reduction="none")
    # 속도는 보조 출력이라 0.2 무게. 위치/그리퍼 정확도를 우선한다.
    return ((cont + 0.2 * speed + 0.2 * buzz) * mask).sum() / mask.sum().clamp(min=1)


def split(episodes, val_ratio, test_ratio):
    """회차 이름 해시로 결정적 3분할 → (train, val, test) 마스크.
    val: 에폭마다 보고 가장 좋은 head 를 고른다 (그래서 val 점수는 낙관적이다).
    test: 학습·선택에 전혀 안 쓰고 마지막에 한 번만 채점한다 (evaluate.py 기본).
    회차가 적어 해시 분할에서 test/val 이 비면 이름 순 마지막 회차로 채운다."""
    n = len(episodes)
    bucket = np.array([zlib.crc32(e.encode()) % 1000 for e in episodes])
    test = bucket < test_ratio * 1000
    val = (bucket >= test_ratio * 1000) & (bucket < (test_ratio + val_ratio) * 1000)
    order = np.argsort(np.array(episodes))
    n_test = max(0, int(round(n * test_ratio)))
    n_val = max(0, int(round(n * val_ratio)))
    if test_ratio > 0.0 and n_test > 0 and not test.any():
        test[order[-n_test:]] = True
    if val_ratio > 0.0 and n_val > 0 and not val.any():
        remaining = order[~test[order]]
        val[remaining[-n_val:]] = True
    train = ~(val | test)
    return torch.from_numpy(train), torch.from_numpy(val), torch.from_numpy(test)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=_Help)
    parser.add_argument("demos")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--epochs", type=int, default=40, help="학습 에폭 수")
    parser.add_argument("--batch", type=int, default=256, help="배치 크기")
    parser.add_argument("--lr", type=float, default=1e-3, help="학습률")
    parser.add_argument("--val-ratio", type=float, default=0.1, help="검증 회차 비율")
    parser.add_argument("--test-ratio", type=float, default=0.1, help="테스트 회차 비율")
    parser.add_argument("--seed", type=int, default=0, help="난수 시드")
    parser.add_argument("--device", default="auto", help="auto | cpu | cuda | mps (auto: CUDA→MPS→CPU)")
    args = parser.parse_args()
    args.device = smol.resolve_device(args.device)
    print(f"[vla] device={smol.describe_device(args.device)}", flush=True)
    torch.manual_seed(args.seed)
    arrays, episodes, vlm_model = load_arrays(args.demos)
    train_mask, val_mask, test_mask = split(episodes, args.val_ratio, args.test_ratio)
    if not val_mask.any():
        val_mask = train_mask.clone()  # 회차가 아주 적을 때 (확인용)
        print("[vla] 경고: 회차가 적어 val 이 비었다 → train 으로 대신 (점수 의미 없음)", flush=True)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "metrics.csv").unlink(missing_ok=True)
    meta = {k: str(v) for k, v in vars(args).items()} | {
        "steps": int(len(episodes)), "train_steps": int(train_mask.sum()), "val_steps": int(val_mask.sum()),
        "test_steps": int(test_mask.sum()), "vlm_model": vlm_model or "",
        "state_names": data.STATE_NAMES, "action_names": data.ACTION_NAMES, "chunk": data.CHUNK}
    (args.out / "config.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2))
    # 리포트가 "진행 중/끝/중단"을 구분할 수 있게 상태 파일을 남긴다.
    finished = False

    def _mark_interrupted():
        if not finished:
            report.set_status(args.out, "interrupted")

    atexit.register(_mark_interrupted)
    report.set_status(args.out, "running")

    head = Head(vlm_dim=arrays["vlm"].shape[1], depth_dim=arrays["depth"].shape[1]).to(args.device)
    optimizer = torch.optim.AdamW(head.parameters(), lr=args.lr, weight_decay=1e-4)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, args.epochs)
    tr = {k: v[train_mask].to(args.device) for k, v in arrays.items()}
    va = {k: v[val_mask].to(args.device) for k, v in arrays.items()}
    best, started = float("inf"), time.time()
    for epoch in range(1, args.epochs + 1):
        head.train()
        order = torch.randperm(len(tr["vlm"]))
        total = 0.0
        for i in range(0, len(order), args.batch):
            idx = order[i: i + args.batch].to(args.device)
            loss = loss_fn(head(tr["vlm"][idx], tr["state"][idx], tr["depth"][idx]), tr["target"][idx], tr["mask"][idx])
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            total += loss.item() * len(idx)
        scheduler.step()
        head.eval()
        with torch.no_grad():
            pred = head(va["vlm"], va["state"], va["depth"])
            val_loss = loss_fn(pred, va["target"], va["mask"]).item()
            # 그리퍼 열림/닫힘이 맞는 비율 (첫 스텝)
            grip_ok = ((pred[:, 0, 6] > 0) == (va["target"][:, 0, 6] > 0)).float().mean().item()
        rate = (time.time() - started) / epoch
        print(f"[vla] epoch {epoch}/{args.epochs} loss {total / len(order):.4f} val {val_loss:.4f} 그리퍼 {grip_ok:.1%}",
              flush=True)
        report.append(args.out, {"time": round(time.time()), "epoch": epoch, "epochs": args.epochs, "sample": 1,
                                 "samples": 1, "loss": round(total / len(order), 5), "lr": scheduler.get_last_lr()[0],
                                 "sec_per_sample": round(rate, 3), "eta_min": round((args.epochs - epoch) * rate / 60, 1)})
        report.append(args.out, {"time": round(time.time()), "epoch": epoch, "epochs": args.epochs,
                                 "val_loss": round(val_loss, 5), "val_decision": round(grip_ok, 4)})
        report.write_report(args.out, title=f"VLA 학습 · {args.out.name}",
                            labels={"decision": "검증 그리퍼 열림/닫힘 정답률", "speed": "속도 (초/에폭)"})
        if val_loss < best:
            best = val_loss
            state = {k: v.detach().cpu() for k, v in head.state_dict().items()}
            torch.save({"state_dict": state, "vlm_dim": arrays["vlm"].shape[1],
                        "depth_dim": arrays["depth"].shape[1], "config": meta}, args.out / "head.pt")
    finished = True
    report.set_status(args.out, "done")
    print(f"[vla] 끝 → {args.out / 'head.pt'} (최저 검증 손실 {best:.4f})")


if __name__ == "__main__":
    main()
