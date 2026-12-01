#!/usr/bin/env python3
"""VLA 헤드 오프라인 평가: test 회차(학습·선택에 안 쓴 것)에서 조교 행동과 얼마나 같은가 (물리 단위).

  ml/.venv/bin/python ml/vla/evaluate.py DEMOS --head artifacts/ml/vla/runs/v1/head.pt [--split test|val|all]

- 연속값: 첫 스텝 평균 절대 오차 (v m/s, w rad/s, 관절 rad, 그리퍼 mm, arm_speed rad/s)
- 그리퍼 열림/닫힘, 부저 켬/끔 일치율, 단계별(접근·집기 …) 관절 오차
닫힌 루프 채점(정책이 직접 몰아서 집기·놓기 성공률)은 시뮬레이터에 정책을 넣어서 한다 (다음 단계).
"""
import argparse
import collections

import data
import numpy as np
import smol
import torch
import train


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("demos")
    parser.add_argument("--head", required=True)
    parser.add_argument("--split", choices=("test", "val", "all"), default="test",
                        help="test = 최종 점수 (기본), val = head 고를 때 본 것 (낙관적), all = 전부")
    parser.add_argument("--device", default="auto", help="auto | cpu | cuda | mps")
    args = parser.parse_args()
    args.device = smol.resolve_device(args.device)
    print(f"[vla-eval] device={smol.describe_device(args.device)}", flush=True)
    saved = torch.load(args.head, map_location="cpu", weights_only=False)
    head = train.Head(vlm_dim=saved["vlm_dim"], depth_dim=saved["depth_dim"], n_act=len(saved.get("config",{}).get("action_names",data.ACTION_NAMES)))
    head.load_state_dict(saved["state_dict"])
    head.to(args.device)
    head.eval()
    val_ratio = float(saved["config"].get("val_ratio", 0.1))
    test_ratio = float(saved["config"].get("test_ratio", 0.1))
    all_episodes = [meta["episode"] for _, meta, _ in data.episodes(args.demos)]
    _, val_mask, test_mask = train.split(all_episodes, val_ratio, test_ratio)
    want = {"val": set(np.array(all_episodes)[val_mask.numpy()]),
            "test": set(np.array(all_episodes)[test_mask.numpy()]),
            "all": set(all_episodes)}[args.split]
    errors, grip, buzz, speed_errors, by_phase = [], [], [], [], collections.defaultdict(list)
    for d, meta, steps in data.episodes(args.demos):
        if meta["episode"] not in want:
            continue
        f = d / "features.npz"
        if not f.exists():
            continue
        z = np.load(f)
        state = torch.from_numpy(np.stack([data.state_vector(s["state"]) for s in steps])).to(args.device)
        targets, _ = data.chunks(steps)
        with torch.no_grad():
            pred = head(torch.from_numpy(z["vlm"]).to(args.device), state,
                        torch.from_numpy(z["depth"]).to(args.device))[:, 0].cpu().numpy()
        for i, (s, p) in enumerate(zip(steps, pred)):
            truth = data.physical_action(targets[i, 0])
            got = data.physical_action(p)
            err = np.abs(got[:7] - truth[:7])
            errors.append(err)
            if len(got) > 8:
                speed_errors.append(abs(got[8] - truth[8]))
            by_phase[s["phase"]].append(err[2:6].mean())
            grip.append((p[6] > 0) == (data.action_vector(s["action"], truth[8])[6] > 0))
            buzz.append((p[7] > 0) == (truth[7] > 0.5))
    if not errors:
        raise SystemExit(f"평가할 {args.split} 회차가 없다 (회차가 적거나 features.npz 없음)")
    e = np.mean(errors, axis=0)
    print(f"[{args.split}] 스텝 {len(errors)}")
    print(f"v {e[0]:.4f} m/s · w {e[1]:.4f} rad/s · 관절 {e[2:6].mean():.4f} rad (j1-4: "
          + ", ".join(f"{x:.3f}" for x in e[2:6]) + f") · 그리퍼 {e[6] * 1000:.2f} mm"
          + (f" · arm_speed {np.mean(speed_errors):.4f} rad/s" if speed_errors else ""))
    print(f"그리퍼 열림/닫힘 일치 {np.mean(grip):.1%} · 부저 일치 {np.mean(buzz):.1%}")
    for phase, values in sorted(by_phase.items()):
        print(f"  {phase:<9} 관절 오차 {np.mean(values):.4f} rad ({len(values)} 스텝)")


if __name__ == "__main__":
    main()
