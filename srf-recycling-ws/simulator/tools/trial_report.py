#!/usr/bin/env python3
"""미션 시험 로그를 진실값과 맞춰 잰다 (recycle_trial.py mission --log-dir 로 남긴 로그 · SIM_DEBUG_GRASP=1 의 [truth] 가 있어야 한다).

  tools/.venv/bin/python simulator/tools/trial_report.py DIR [DIR ...]

- 집기: 종류·자세 (서 있음/누움) 별 집기 동작 수 · "집었다" 판정 · 실제로 들고 있음 (바로 뒤 [truth] 의 held) · 거짓 성공 · 실패 까닭
- 집기 자리 오차: [pick] 의 지도 좌표와 그때 [truth] 의 같은 종류 바닥 물품 가운데 거리 (중간 · 90 % · 최대)
- 찾기: [look] 영상 수, 숙임별 빈 화면 비율·고른 수, 기억한 곳 가 봄·거기서 찾음
"""
import collections
import glob
import math
import re
import sys
from pathlib import Path

FOUND = re.compile(r"\[found\] (\w+)/")
PICK = re.compile(r"\[pick\] 집기 \(([-\d.]+),([-\d.]+),[-\d.]+\) 지도\(([-\d.]+),([-\d.]+)")
POSE = re.compile(r"\[pick\] (서 있다|누웠다)")
RETRY = re.compile(r"\[retry\] (확인: [^(—]+)")
LOOK = re.compile(r"\[look\] \w+ 고개 [-\d.]+,([-\d.]+) 검출(.*) → (.*)")
ITEM = re.compile(r"(\w+)#\d+ (\S+) \(([-\d.]+),([-\d.]+),([-\d.]+)\)")


def percentile(values, q):
    values = sorted(values)
    return values[min(len(values) - 1, int(len(values) * q))] if values else float("nan")


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    files = [f for d in sys.argv[1:] for f in sorted(glob.glob(str(Path(d) / "seed*.log")))]
    attempts, said, held, false_ok = collections.Counter(), collections.Counter(), collections.Counter(), collections.Counter()
    why = collections.Counter()
    errors = collections.defaultdict(list)
    looks, empty, chosen = collections.Counter(), collections.Counter(), collections.Counter()
    memory_visits = memory_found = 0
    for path in files:
        kind = pose = None
        pending_pick = None   # (종류, 지도 x, y) — 다음 [truth] 에서 오차를 잰다
        pending_held = None   # (종류, 자세) — "집었다" 다음 [truth] 에서 실제로 들었나
        for line in open(path, errors="ignore"):
            if m := FOUND.search(line):
                kind = m.group(1)
            if m := POSE.search(line):
                if kind:
                    pose = (kind, m.group(1))
                    attempts[pose] += 1
            if m := PICK.search(line):
                if kind:
                    pending_pick = (kind, float(m.group(3)), float(m.group(4)))
            if "[picked] 집었다" in line and pose:
                said[pose] += 1
                pending_held = pose
            if (m := RETRY.search(line)) and pose:
                why[(pose, m.group(1).strip()[:30])] += 1
            if "[truth]" in line:
                items = ITEM.findall(line)
                if pending_pick:
                    k, x, y = pending_pick
                    near = [math.hypot(float(ix) - x, float(iy) - y) for c, st, ix, iy, _ in items if c == k and st.startswith("work")]
                    if near and min(near) < 0.4:
                        errors[k].append(min(near))
                    pending_pick = None
                if pending_held:
                    k = pending_held[0]
                    if any(c == k and st == "held" for c, st, *_ in items):
                        held[pending_held] += 1
                    else:
                        false_ok[pending_held] += 1
                    pending_held = None
            if m := LOOK.search(line):
                tilt = m.group(1)
                looks[tilt] += 1
                if m.group(2).strip().startswith("없음"):
                    empty[tilt] += 1
                if "고른 것 없음" not in m.group(3):
                    chosen[tilt] += 1
            if "[memory] 가 본다" in line:
                memory_visits += 1
            if "[found]" in line and "(기억한 곳)" in line:
                memory_found += 1
    print(f"로그 {len(files)} 개")
    print("\n## 집기 (실제 = 바로 뒤 [truth] 에서 held)")
    for pose in sorted(attempts):
        n = attempts[pose]
        print(f"  {pose[0]:5s} {pose[1]}: 동작 {n} · 판정 {said[pose]} · 실제 {held[pose]} ({100 * held[pose] / n:.0f}%) · 거짓 성공 {false_ok[pose]}")
    print("  실패 까닭:")
    for (pose, reason), count in why.most_common(8):
        print(f"    {count:3d} {pose[0]} {pose[1]} — {reason}")
    print("\n## 집기 자리 오차 (진실값과)")
    for kind, values in sorted(errors.items()):
        print(f"  {kind:5s} {len(values)} 번: 중간 {100 * percentile(values, 0.5):.1f} cm · 90% {100 * percentile(values, 0.9):.1f} cm · 최대 {100 * max(values):.1f} cm")
    print("\n## 찾기")
    total = sum(looks.values())
    print(f"  영상 {total} · 고른 것 {sum(chosen.values())} ({100 * sum(chosen.values()) / max(1, total):.0f}%)")
    for tilt in sorted(looks):
        print(f"  숙임 {tilt}: 영상 {looks[tilt]} · 빈 화면 {100 * empty[tilt] / looks[tilt]:.0f}% · 고른 것 {chosen[tilt]}")
    print(f"  기억한 곳 가 봄 {memory_visits} · 거기서 찾음 {memory_found}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
