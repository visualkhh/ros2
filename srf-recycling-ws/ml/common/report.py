#!/usr/bin/env python3
"""학습 보고서 (YOLO 의 results.csv / results.png 처럼): RUN/metrics.csv → RUN/report.html.

  train.py 가 기록할 때마다 자동으로 다시 쓴다. 브라우저로 열어 두면 30초마다 새로 고친다.
  ml/.venv/bin/python ml/common/report.py RUN                      # 다시 그리기
  ml/.venv/bin/python ml/common/report.py RUN --from-log train.log  # 콘솔 로그로 metrics.csv 만들기 (이전 실행용)
"""
import argparse
import csv
import html
import json
import re
import time
from pathlib import Path

FIELDS = ["time", "epoch", "epochs", "sample", "samples", "loss", "lr", "sec_per_sample", "eta_min",
          "val_loss", "val_decision", "val_json"]


def append(run, row):
    path = Path(run) / "metrics.csv"
    new = not path.exists()
    with path.open("a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            writer.writeheader()
        writer.writerow({k: row.get(k, "") for k in FIELDS})


def read(run):
    path = Path(run) / "metrics.csv"
    return list(csv.DictReader(path.open())) if path.exists() else []


def set_status(run, state, **extra):
    """RUN/status.json 에 running/done/interrupted 와 phase 등을 기록한다."""
    path = Path(run) / "status.json"
    old = {}
    if path.exists():
        try:
            old = json.loads(path.read_text())
        except Exception:
            old = {}
    data = old | {"state": state, "time": round(time.time())} | extra
    data.setdefault("started", data["time"])
    path.write_text(json.dumps(data, ensure_ascii=False))


def svg_chart(title, points, color, y_label, height=220, width=640, zoom=False, extra=None, note=""):
    """points: [(x, y)]. 축·눈금이 있는 꺾은선 (의존성 없이 SVG).
    zoom=True 면 y축을 0 이 아니라 값 범위에 맞춘다 (손실이 천천히 내려가는 것이 보이게). extra=[(points, color)] 는 흐린 보조 선."""
    if not points:
        return f"<div class='chart empty'><h3>{html.escape(title)}</h3><p>아직 값이 없다{html.escape(note)}</p></div>"
    extra = extra or []
    allp = points + [p for series, _ in extra for p in series]
    xs = [p[0] for p in allp]
    ys = [p[1] for p in allp]
    x0, x1 = min(xs), max(xs) if max(xs) > min(xs) else min(xs) + 1
    if zoom:
        pad = (max(ys) - min(ys)) * 0.08 or abs(max(ys)) * 0.05 or 0.1
        y0, y1 = min(ys) - pad, max(ys) + pad
    else:
        y0, y1 = min(0.0, min(ys)), max(ys) * 1.05 if max(ys) > 0 else 1.0
    left, right, top, bottom = 64, 12, 10, 28
    w, h = width - left - right, height - top - bottom
    sx = lambda x: left + (x - x0) / (x1 - x0) * w  # noqa: E731
    sy = lambda y: top + h - (y - y0) / (y1 - y0) * h  # noqa: E731
    line = lambda pts: " ".join(f"{'M' if i == 0 else 'L'}{sx(x):.1f},{sy(y):.1f}" for i, (x, y) in enumerate(pts))  # noqa: E731
    dots = "".join(f"<circle cx='{sx(x):.1f}' cy='{sy(y):.1f}' r='3' fill='{color}'/>" for x, y in points) \
        if len(points) <= 30 else ""
    faint = "".join(f"<path d='{line(series)}' fill='none' stroke='{c}' stroke-width='1.5' opacity='0.35'/>" for series, c in extra)
    grid = ""
    for k in range(5):
        v = y0 + (y1 - y0) * k / 4
        grid += (f"<line x1='{left}' x2='{left + w}' y1='{sy(v):.1f}' y2='{sy(v):.1f}' class='grid'/>"
                 f"<text x='{left - 6}' y='{sy(v) + 4:.1f}' text-anchor='end'>{v:.3g}</text>")
    for k in range(5):
        v = x0 + (x1 - x0) * k / 4
        grid += f"<text x='{sx(v):.1f}' y='{height - 8}' text-anchor='middle'>{v:.3g}</text>"
    last = points[-1][1]
    return (f"<div class='chart'><h3>{html.escape(title)} <span>{last:.4g}</span></h3>"
            f"<svg viewBox='0 0 {width} {height}' role='img' aria-label='{html.escape(title)}'>{grid}{faint}"
            f"<path d='{line(points)}' fill='none' stroke='{color}' stroke-width='2'/>{dots}"
            f"<text x='{left}' y='{top + 10}' class='unit'>{html.escape(y_label)}</text></svg></div>")


def read_jsonl(path):
    rows = []
    if Path(path).exists():
        for line in Path(path).read_text().splitlines():
            try:
                rows.append(json.loads(line))
            except Exception:
                pass
    return rows


def segment_losses(progress, num, window=8):
    """누적 평균 손실(에폭 안에서 계속 평균)에서 로그 구간별 손실을 되살린다 → 이동 평균.
    누적 평균은 금방 평평해져 "지금 좋아지는지" 가 안 보인다."""
    raw, prev_epoch, prev_s, prev_l = [], None, 0.0, 0.0
    for x, r in progress:
        epoch, s, l = num(r, "epoch"), num(r, "sample"), num(r, "loss")
        if l is None:
            continue
        if epoch != prev_epoch:
            prev_epoch, prev_s, prev_l = epoch, 0.0, 0.0
        if s > prev_s:
            raw.append((x, (l * s - prev_l * prev_s) / (s - prev_s)))
        prev_s, prev_l = s, l
    return [(raw[i][0], sum(v for _, v in raw[max(0, i - window + 1): i + 1]) / len(raw[max(0, i - window + 1): i + 1]))
            for i in range(len(raw))]


def clock(t):
    return time.strftime("%H:%M", time.localtime(t))


def minutes(sec):
    sec = int(sec)
    return f"{sec // 3600}시간 {sec % 3600 // 60}분" if sec >= 3600 else f"{sec // 60}분"


def validation_html(validations):
    """검증 기록 표 + 가장 최근 검증에서 모델이 실제로 낸 답."""
    if not validations:
        return ""
    tasks = []
    for v in validations:
        for t in (v.get("tasks") or {}):
            if t not in tasks:
                tasks.append(t)
    head = "".join(f"<th>{html.escape(t)}</th>" for t in tasks)
    body = ""
    for v in reversed(validations[-12:]):
        cells = ""
        for t in tasks:
            d = (v.get("tasks") or {}).get(t)
            cells += f"<td>{d['ok']}/{d['n']}</td>" if d else "<td>-</td>"
        pos = v["epoch"] - 1 + v["sample"] / v["total"]
        body += (f"<tr><td>{clock(v['time'])}</td><td>{pos:.2f}</td><td>{v['val_loss']:.4f}</td>"
                 f"<td>{v['parsed']:.0%}</td>{cells}</tr>")
    table = ("<h3>검증 기록 <span class='muted'>(최근 12번, 새것이 위)</span></h3><table><tr><th>시각</th><th>에폭 위치</th><th>검증 손실</th>"
             f"<th>JSON</th>{head}</tr>{body}</table>")
    last = validations[-1]
    rows = ""
    for item in last.get("outputs") or []:
        mark = "<b class='ok'>✓</b>" if item.get("ok") else "<b class='bad'>✗</b>"
        rows += (f"<tr><td>{html.escape(item.get('task', ''))}</td><td>{mark}</td>"
                 f"<td><code>{html.escape(str(item.get('truth', ''))[:260])}</code></td>"
                 f"<td><code>{html.escape(str(item.get('pred', ''))[:260])}</code></td></tr>")
    samples = (f"<h3>지금 모델이 낸 답 <span class='muted'>(검증 {clock(last['time'])}, 에폭 위치 "
               f"{last['epoch'] - 1 + last['sample'] / last['total']:.2f})</span></h3>"
               f"<table><tr><th>과제</th><th>판정</th><th>정답</th><th>모델 출력</th></tr>{rows}</table>") if rows else ""
    return table + samples


def write_report(run, title=None, labels=None):
    labels = {"decision": "검증 판단 정답률 (다음 step)", "speed": "속도 (초/샘플)"} | (labels or {})
    run = Path(run)
    rows = read(run)
    num = lambda r, k: float(r[k]) if r.get(k) not in (None, "") else None  # noqa: E731
    progress = [(num(r, "epoch") - 1 + num(r, "sample") / num(r, "samples"), r) for r in rows if r.get("sample")]
    loss = [(x, num(r, "loss")) for x, r in progress if num(r, "loss") is not None]
    speed = [(x, num(r, "sec_per_sample")) for x, r in progress if num(r, "sec_per_sample") is not None]
    lr = [(x, num(r, "lr")) for x, r in progress if num(r, "lr") is not None]
    val = [(num(r, "epoch"), r) for r in rows if r.get("val_loss")]
    val_loss = [(e, num(r, "val_loss")) for e, r in val]
    val_dec = [(e, num(r, "val_decision")) for e, r in val if r.get("val_decision")]
    # 에폭 중간 검증(validation.jsonl)이 있으면 그것으로 그린다 — 에폭이 끝나길 기다리지 않아도 된다.
    seen = {}
    for v in read_jsonl(run / "validation.jsonl"):
        seen[(v.get("epoch"), v.get("sample"))] = v  # 이어 학습으로 겹친 기록은 나중 것이 이긴다
    validations = sorted(seen.values(), key=lambda v: v["time"])
    if validations:
        pos = lambda v: v["epoch"] - 1 + v["sample"] / v["total"]  # noqa: E731
        val_loss = [(pos(v), v["val_loss"]) for v in validations]
        val_dec = [(pos(v), v["decision"]) for v in validations if v.get("decision") is not None]
    recent = segment_losses(progress, num)
    last = progress[-1][1] if progress else {}
    done = bool(last) and last.get("epoch") == last.get("epochs") and last.get("sample") == last.get("samples")
    pct = 100.0 * progress[-1][0] / float(last["epochs"]) if progress else 0.0
    eta = last.get("eta_min") or "-"
    config = (run / "config.json").read_text() if (run / "config.json").exists() else "{}"

    # 상태: train.py 가 쓰는 status.json(실행/완료/중단) + metrics.csv 마지막 기록 경과 시간.
    status_path = run / "status.json"
    status_data = {}
    if status_path.exists():
        try:
            status_data = json.loads(status_path.read_text())
        except Exception:
            status_data = {}
    metrics_path = run / "metrics.csv"
    last_mtime = metrics_path.stat().st_mtime if metrics_path.exists() else 0.0
    age = time.time() - last_mtime if last_mtime else 0.0
    last_update = time.strftime("%H:%M:%S", time.localtime(last_mtime)) if last_mtime else "-"
    state = status_data.get("state")
    phase = status_data.get("phase")
    test_status = {}
    test_path = run / "test_status.json"
    if test_path.exists():
        try:
            test_status = json.loads(test_path.read_text())
        except Exception:
            test_status = {}
    test_state = test_status.get("state")
    test_done = int(test_status.get("done", 0) or 0)
    test_total = int(test_status.get("total", 0) or 0)
    test_pct = 100.0 * test_done / test_total if test_total else 0.0
    test_time = test_status.get("time")
    test_update = time.strftime("%H:%M:%S", time.localtime(test_time)) if test_time else "-"
    refresh = False
    if test_state == "running":
        status = f"test 채점 중 {test_done}/{test_total} ({test_pct:.1f}%) · {test_update}"
        refresh = True
    elif state == "interrupted":
        status = f"중단됨 (마지막 {pct:.1f}%)"
    elif state == "running" and phase == "validation":
        status = "검증 중 (val loss + 생성 채점)"
        refresh = True
    elif state == "running":
        status = f"학습 중 {pct:.1f}% · 남은 시간 약 {eta}분"
        refresh = True
    elif done or state == "done":
        status = "학습 끝"
        if test_state == "done":
            status += f" · test 완료 ({test_done}/{test_total})"
        else:
            status += " · test 대기/없음"
    elif last_mtime and age > 600:
        status = f"멈춤/중단 의심 (마지막 {pct:.1f}% · {int(age / 60)}분 전)"
    elif last:
        status = f"진행 중 {pct:.1f}% · 남은 시간 약 {eta}분"
        refresh = True
    else:
        status = "기록 없음"
    test_html = ""
    test_metrics = test_status.get("metrics") or {}
    if test_state == "done" and test_metrics:
        def _p(key):
            value = test_metrics.get(key)
            return f"{float(value):.1%}" if value is not None else "-"
        test_html = (f"<div class='muted'>test · step {_p('decision_step')} · "
                     f"pick {_p('decision_pick')} · navigate {_p('decision_navigate')} · place {_p('decision_place')} · "
                     f"detect P {_p('detect_precision')} / R {_p('detect_recall')}</div>")
    refresh_meta = '<meta http-equiv="refresh" content="30">' if refresh else ""

    # 지금 상황: 시작·경과·예상 종료·속도·체크포인트 + 설정·데이터
    started = status_data.get("started")
    facts = []
    if started:
        elapsed = (status_data.get("time", time.time()) if state in ("done", "interrupted") else time.time()) - started
        facts.append(f"시작 {clock(started)} · 경과 {minutes(elapsed)}")
    if refresh and eta not in ("-", "") and phase != "validation":
        facts.append(f"예상 종료 {clock(time.time() + float(eta) * 60)}")
    if last.get("sec_per_sample"):
        facts.append(f"속도 {1 / float(last['sec_per_sample']):.1f} 샘플/초")
    if status_data.get("checkpoint"):
        facts.append(f"마지막 체크포인트 step {status_data['checkpoint']} ({clock(status_data['checkpoint_time'])})")
    try:
        cfg = json.loads(config)
    except Exception:
        cfg = {}
    setup = " · ".join(f"{k} {cfg[k]}" for k in ("device", "batch", "lr", "rank", "epochs") if cfg.get(k))
    data_info = ""
    dataset = {}
    if (run / "dataset.json").exists():
        try:
            dataset = json.loads((run / "dataset.json").read_text())
        except Exception:
            dataset = {}
    if dataset:
        mix = " · ".join(f"{k} {v}" for k, v in (dataset.get("tasks") or {}).items())
        data_info = f"학습 문항 {dataset.get('train_rows', '-')} ({mix}) · 검증 문항 {dataset.get('val_rows', '-')}"
    facts_html = "".join(f"<div class='muted'>{html.escape(f)}</div>" for f in (" · ".join(facts), setup, data_info) if f)
    legend = """<details><summary>숫자 읽는 법</summary><ul class="muted">
<li><b>학습 손실</b> — 모델이 정답 글자를 못 맞히는 정도. 낮을수록 좋다. 진한 선은 최근 구간 평균(지금 좋아지는지), 흐린 선은 에폭 시작부터의 누적 평균이다. 에폭이 바뀌면 누적 평균은 다시 시작한다.</li>
<li><b>검증 손실</b> — 학습에 안 쓴 문항에서의 손실. 학습 손실은 내려가는데 이것이 계속 오르면 외우기(과적합)이다.</li>
<li><b>판정(✓/✗)</b> — 검증 문항에 모델이 직접 답을 써 보고 규칙 정답과 비교한다. step: 첫 동작의 이름·대상이 같은가 · detect/fixtures: 정답을 모두 찾고(상자 겹침 IoU≥0.5) 군더더기가 없는가 · where: 보이는지(+상자).</li>
<li>검증은 에폭이 끝날 때뿐 아니라 일정 샘플마다 돈다. 검증하는 동안은 학습이 잠시 멈춘다.</li></ul></details>"""
    page = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
{refresh_meta}
<title>{html.escape(title or 'VLM 학습 ' + run.name)}</title>
<style>
:root{{--bg:#fafaf9;--fg:#1c1917;--muted:#78716c;--card:#fff;--line:#e7e5e4}}
@media (prefers-color-scheme:dark){{:root{{--bg:#1c1917;--fg:#f5f5f4;--muted:#a8a29e;--card:#292524;--line:#44403c}}}}
body{{margin:0;padding:16px;background:var(--bg);color:var(--fg);font:14px/1.5 system-ui,sans-serif}}
main{{max-width:1340px;margin:auto}} h1{{font-size:20px;margin:0 0 4px}} .muted{{color:var(--muted)}}
.bar{{height:10px;background:var(--line);border-radius:5px;overflow:hidden;margin:10px 0 16px}}
.bar>div{{height:100%;width:{pct:.1f}%;background:#2563eb}}
.grid2{{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:12px}}
.chart{{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:10px 12px}}
.chart h3{{margin:0 0 6px;font-size:14px;font-weight:600}} .chart h3 span{{float:right;color:var(--muted);font-weight:500}}
svg{{width:100%;height:auto}} svg text{{fill:var(--muted);font-size:11px}} svg .grid{{stroke:var(--line)}}
table{{border-collapse:collapse;width:100%;font-size:12px;margin:6px 0 14px;background:var(--card)}}th,td{{border:1px solid var(--line);padding:4px 8px;text-align:left;vertical-align:top}}th{{white-space:nowrap}}code{{font:11px ui-monospace,monospace;word-break:break-all}}.ok{{color:#16a34a}}.bad{{color:#dc2626}}summary{{cursor:pointer;margin:8px 0}}
pre{{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:10px;overflow:auto;font-size:12px}}
</style></head><body><main>
<h1>{html.escape(title or 'VLM 학습 · ' + run.name)}</h1>
<div class="muted">{status} · 에폭 {last.get('epoch', '-')}/{last.get('epochs', '-')} · 샘플 {last.get('sample', '-')}/{last.get('samples', '-')} · 마지막 기록 {last_update}</div>
{facts_html}
{test_html}
<div class="bar"><div></div></div>
<div class="grid2">
{svg_chart('학습 손실 (진한 선: 최근 구간 · 흐린 선: 누적 평균)', recent or loss, '#2563eb', 'loss', zoom=True, extra=[(loss, '#2563eb')] if recent else None)}
{svg_chart('검증 손실 (낮을수록 좋음)', val_loss, '#dc2626', 'val loss', zoom=True, note=' — 첫 검증 전')}
{svg_chart(labels['decision'], val_dec, '#16a34a', '0~1', note=' — 첫 검증 전')}
{svg_chart('학습률', lr, '#9333ea', 'lr')}
{svg_chart(labels['speed'], speed, '#ea580c', '초')}
</div>
{validation_html(validations)}
{legend}
<h3>설정</h3><pre>{html.escape(config)}</pre>
<p class="muted">x축 = 에폭 (1.5 = 2번째 에폭 절반). 원본 값: metrics.csv</p>
</main></body></html>"""
    (run / "report.html").write_text(page)


LOG_LINE = re.compile(r"\[train\] epoch (\d+)/(\d+) (\d+)/(\d+) loss ([\d.]+) \(([\d.]+)s")


def from_log(run, log):
    path = Path(run) / "metrics.csv"
    if path.exists():
        path.unlink()
    for line in Path(log).read_text().splitlines():
        m = LOG_LINE.search(line)
        if m:
            epoch, epochs, sample, samples, loss, rate = m.groups()
            left = (int(epochs) - int(epoch)) * int(samples) + int(samples) - int(sample)
            append(run, {"epoch": epoch, "epochs": epochs, "sample": sample, "samples": samples, "loss": loss,
                         "sec_per_sample": rate, "eta_min": round(left * float(rate) / 60)})


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--from-log", type=Path)
    parser.add_argument("--watch", type=float, default=0, help="N초마다 로그를 다시 읽어 갱신 (이전 실행용)")
    args = parser.parse_args()
    args.run.mkdir(parents=True, exist_ok=True)
    while True:
        if args.from_log:
            from_log(args.run, args.from_log)
        write_report(args.run)
        print(f"[report] {args.run / 'report.html'}", flush=True)
        if not args.watch:
            break
        rows = read(args.run)
        if rows and rows[-1]["epoch"] == rows[-1]["epochs"] and rows[-1]["sample"] == rows[-1]["samples"]:
            break
        time.sleep(args.watch)


if __name__ == "__main__":
    main()
