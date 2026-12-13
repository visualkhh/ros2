#!/usr/bin/env python3
"""분리수거 로그에서 집기 시도마다 숫자를 뽑는다 (진실값과 맞춰 본다 — memory: feedback-measure-against-truth).

  tools/pick_report.py [/tmp/srf_recycling_ws_simulator.log ...]

시도 하나 = "[줍기] <마커> 몸 앞 …" 줄부터 "[분리수거] 줍기 … done|failed" 줄까지.
  - 정렬: "[집기 시야]" 손끝 − 물체 (cm)
  - 쥠: DEBUG grasp 의 "쥠 1" 이 나온 적 · 들린 최대 높이 (진실값 물체 z)
  - 결과: done / failed (까닭)
"""
import re
import sys
from collections import Counter

PICK = re.compile(r"\[줍기\] (\S+) 몸 앞 \(([-\d.]+), ([-\d.]+)\) 윗면 ([\d.]+) → (\S+)")
END = re.compile(r"\[분리수거\] 줍기 (\S+) → (done|failed|stopped): (.*)")
ALIGN = re.compile(r"\[집기 시야\].*손끝 − 물체 ([-+\d.]+), ([-+\d.]+) cm")
GRASP = re.compile(r"DEBUG grasp\] .*손끝 \(([-\d.]+),([-\d.]+),([-\d.]+)\) \| 물체 \(([-\d.]+),([-\d.]+),z([-\d.]+)\) 쥠 (\d)")
LIFT = re.compile(r"\[줍기\] .*(얹혔다|비켜도|옆으로)")


def report(path):
    rows, cur = [], None
    for line in open(path, errors="replace"):
        m = PICK.search(line)
        if m:
            cur = dict(name=m[1], front=float(m[2]), side=float(m[3]), top=float(m[4]), kind=m[5], align=None, held=False, lift=0.0, tip_z=None, note="")
            continue
        if cur is None:
            continue
        if (m := ALIGN.search(line)):
            cur["align"] = (float(m[1]), float(m[2]))
        if (m := GRASP.search(line)):
            if cur["tip_z"] is None:
                cur["tip_z"] = float(m[3])
            cur["held"] |= m[7] == "1"
            cur["lift"] = max(cur["lift"], float(m[6]))
        if LIFT.search(line):
            cur["note"] += LIFT.search(line)[1] + " "
        if (m := END.search(line)):
            cur["result"], cur["why"] = m[2], m[3][:60]
            rows.append(cur)
            cur = None
    return rows


def main():
    rows = [r for p in (sys.argv[1:] or ["/tmp/srf_recycling_ws_simulator.log"]) for r in report(p)]
    print(f"{'마커':8} {'종류':6} {'앞 cm':>6} {'옆 cm':>6} {'윗면':>5} {'정렬(x,y cm)':>14} {'손끝z':>6} {'쥠':>3} {'들림 cm':>8}  결과")
    for r in rows:
        al = f"{r['align'][0]:+.1f},{r['align'][1]:+.1f}" if r["align"] else "-"
        tz = f"{r['tip_z'] * 100:.1f}" if r["tip_z"] is not None else "-"
        print(f"{r['name']:8} {r['kind'][:6]:6} {r['front'] * 100:6.1f} {r['side'] * 100:6.1f} {r['top'] * 100:5.1f} {al:>14} {tz:>6} {'예' if r['held'] else '-':>3} {r['lift'] * 100:8.1f}  {r['result']} {r['note']}{'' if r['result'] == 'done' else r['why']}")
    c = Counter(r["result"] for r in rows)
    kinds = Counter((r["kind"][:2], r["result"]) for r in rows)
    print(f"\n시도 {len(rows)} · 성공 {c['done']} · 실패 {c['failed']} · 쥐었다가 놓침 {sum(1 for r in rows if r['held'] and r['result'] != 'done')}")
    print("누움/섬별:", dict(kinds))


if __name__ == "__main__":
    main()
