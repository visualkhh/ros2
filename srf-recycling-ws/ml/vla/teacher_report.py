#!/usr/bin/env python3
"""조교 시험장 표: vla_demos --pick-only 의 episodes.jsonl → 구간별 회차 수 · 조교 성공률 (90 % 아래 '!', 30 회 아래 '?').

    python3 ml/vla/teacher_report.py artifacts/datasets/vla/teacher-eval/episodes.jsonl
"""
import json
import sys
from collections import Counter, defaultdict


def table(title, rows, key, bins):
    groups = defaultdict(list)
    for r in rows:
        k = key(r)
        if k is not None:
            groups[k].append(r["success"])
    print(f"\n## {title}")
    print("| 구간 | 회차 | 성공률 | |")
    print("|---|---|---|---|")
    for b in bins if bins else sorted(groups):
        ok = groups.get(b, [])
        if not ok:
            continue
        rate = 100.0 * sum(ok) / len(ok)
        mark = ("!" if rate < 90 else "") + ("?" if len(ok) < 30 else "")
        print(f"| {b} | {len(ok)} | {rate:.0f} % | {mark} |")


def cut(v, edges, unit=""):
    for lo, hi in zip(edges, edges[1:]):
        if lo <= v < hi:
            return f"{lo:g}~{hi:g}{unit}"
    return None


def main():
    rows = [json.loads(line) for line in open(sys.argv[1]) if line.strip()]
    rows = [r for r in rows if "pick" in r]
    if not rows:
        sys.exit("pick 회차가 없다 (vla_demos --pick-only)")
    ok = sum(r["success"] for r in rows)
    print(f"# 조교 시험 {len(rows)} 회 — 성공 {ok} ({100.0 * ok / len(rows):.1f} %)")
    print("실패 까닭:", dict(Counter(f"{r['reason']}@{r.get('fail_phase', '')}" for r in rows if not r["success"]).most_common()))
    rs = sorted(r["pick"]["r"] for r in rows)
    print(f"닿는 거리 (어깨 → 물체 가운데): {rs[0]:.3f} ~ {rs[-1]:.3f} m")
    step = (rs[-1] - rs[0]) / 4 or 1.0
    r_edges = [round(rs[0] + step * i, 3) for i in range(4)] + [rs[-1] + 1e-6]
    table("거리 (m, 어깨 기준)", rows, lambda r: cut(r["pick"]["r"], r_edges), [f"{lo:g}~{hi:g}" for lo, hi in zip(r_edges, r_edges[1:])])
    table("좌우 각 |deg|", rows, lambda r: cut(abs(r["pick"]["bearing_deg"]), [0, 30, 60, 91], "°"), ["0~30°", "30~60°", "60~91°"])
    table("모양", rows, lambda r: "누움" if r["pick"]["lying"] else "서 있음", ["서 있음", "누움"])
    axis = [0, 10, 20, 30, 45, 60, 91]
    table("누운 것: 긴 축 - 방사 방향 (deg)", rows, lambda r: cut(r["pick"]["axis_deg"], axis, "°") if r["pick"]["lying"] else None,
          [f"{lo:g}~{hi:g}°" for lo, hi in zip(axis, axis[1:])])
    gap = lambda r: cut(r["pick"]["gap"] * 100, [-100, 2, 5, 1000], "cm")  # noqa: E731
    table("벽 · 상자 · 수거함 바깥면까지", rows, gap, ["-100~2cm", "2~5cm", "5~1000cm"])
    table("벽 0~5 cm 의 면 종류", rows, lambda r: r["pick"]["near"] if r["pick"]["gap"] < 0.05 else None, None)
    table("벽 거리 × 모양", rows, lambda r: f"{gap(r)} · {'누움' if r['pick']['lying'] else '서 있음'}", None)
    near = [r for r in rows if r["pick"]["gap"] < 0.05 and "wall_deg" in r["pick"]]
    side = lambda r: f"{int(r['pick']['wall_deg'] // 45 * 45)}~{int(r['pick']['wall_deg'] // 45 * 45 + 45)}°"  # noqa: E731
    table("벽 0~5 cm: 면 방향 (0 = 물체 너머 · 90 = 옆 · 180 = 몸 쪽) × 벽 거리 × 모양 (누운 것은 긴 축 30° 안)",
          [r for r in near if not r["pick"]["lying"] or r["pick"]["axis_deg"] <= 30],
          lambda r: f"{side(r)} · {gap(r)} · {'누움' if r['pick']['lying'] else '서 있음'}", None)
    aligned = [r for r in rows if r["pick"]["lying"] and r["pick"]["axis_deg"] <= 30]
    table("누운 것 (긴 축 30° 안): 거리", aligned, lambda r: cut(r["pick"]["r"], r_edges), [f"{lo:g}~{hi:g}" for lo, hi in zip(r_edges, r_edges[1:])])
    table("누운 것 (긴 축 30° 안): 종류", aligned, lambda r: r["category"] + (" (찌그러짐)" if "crushed" in r["variant"] else ""), None)
    for shape, lying in (("서 있음", False), ("누움 (30° 안)", True)):
        s = [r for r in rows if r["pick"]["lying"] == lying and (not lying or r["pick"]["axis_deg"] <= 30) and not r["success"]]
        print(f"\n{shape} 실패 까닭:", dict(Counter(f"{r['reason']}@{r.get('fail_phase', '')}" for r in s).most_common()))
    table("종류", rows, lambda r: r["category"] + (" (찌그러짐)" if "crushed" in r["variant"] else ""), None)
    table("물품 (variant)", rows, lambda r: r["variant"] + (" 누움" if r["pick"]["lying"] else ""), None)
    lens = sorted(r["steps"] for r in rows if r["success"])
    if lens:
        print(f"\n성공 회차 길이: {lens[0]} ~ {lens[-1]} 스텝 (가운데 {lens[len(lens) // 2]}, 10 Hz)")


if __name__ == "__main__":
    main()
