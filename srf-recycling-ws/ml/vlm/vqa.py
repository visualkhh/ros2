#!/usr/bin/env python3
"""srf_recycling_ws_dataset 의 labels.jsonl → VLM 질문·답(VQA) jsonl.

  ml/.venv/bin/python ml/vlm/vqa.py DATASET_DIR [DATASET_DIR ...] --out vqa.jsonl

한 줄: {"image": 절대경로, "task": step|detect|fixtures|where, "question", "answer"(JSON 문자열), "expect", "context"}
- step: 엔진 vlm/step 과 같은 과제 (task + 로봇 상태 + 이력 → 다음 step 목록). 질문·답은 데이터 공장(dataset.cpp)이
  엔진과 같은 C++ 함수(ai::step_prompt · ai::rule_steps)로 이미 만들어 labels.jsonl 의 "steps" 에 넣었다 — 여기서는
  맥락 한 줄만 앞에 붙인다. expect = 첫 step 이름 (navigate·pick·place·press·wait·done·fail).
- fixtures: 보이는 바구니·매트 전부 {"name","bbox"} (맥락 없이 — 지도가 없을 때 쓴다)
- detect: 보이는 물체 전부 (엔진 vlm/detect, 탐사·주기 관찰·규칙 정책의 물체 고르기).
- where: 바구니·매트 위치 (보조 과제).
- 질문 앞에 맥락 한 줄 (context_line): 지금 화면 안의 지도 마커(매트·바구니·호출 패널·버튼) 상자.
  엔진 vlm 노드(engine/nodes/vlm/vlm.cpp marker_context)가 지도 마커 + TF + 카메라 화각으로 똑같이 만든다
  (꼭짓점 8 + 중심 2 투영, 화면 안 점들의 상자, 가림 무시) — 형식이 하나라도 다르면 학습한 것을 못 쓴다.
- 정답은 장면 설정이 아니라 **그 이미지에 실제로 보이는 것**으로 정한다 (가려짐·화면 밖 반영).
- bbox 는 이미지 크기에 대한 0~1000 정수 [x0, y0, x1, y1] (해상도와 무관하게 같은 토큰).
"""
import argparse
import math
import json
import random
from pathlib import Path

RECYCLABLE = ("can", "pet", "paper")
BIN_WORDS = {"bin_can": "can bin", "bin_pet": "PET bin", "bin_paper": "paper bin", "work_mat": "work mat"}
MIN_RATIO = 0.3  # 이보다 많이 가려진 물체는 "보인다"고 치지 않는다
CONTEXT_KINDS = ("pick", "drop", "panel", "button")  # 맥락에 넣는 마커 종류 (점 마커: 접근 자세·사람·집은 뺀다)


def norm_box(box, width, height):
    x0, y0, x1, y1 = box
    # 0.5 는 올린다 (파이썬 round 는 짝수 쪽 → C++ 와 어긋난다. 엔진 vlm.cpp 도 floor(v + 0.5))
    return [math.floor(v * 1000 / size + 0.5) for v, size in ((x0, width), (y0, height), (x1, width), (y1, height))]


def visible_objects(label):
    return [o for o in label["objects"] if o["visible"] and o["bbox"] and o["visible_ratio"] >= MIN_RATIO]


def short(o):
    return o["variant"].split("/", 1)[-1]


def context_line(label):
    """화면 안 지도 마커 → "Map markers in view: bin_can (drop) [x0,y0,x1,y1]; ..." (이름순, 0~1000)"""
    w, h = label["width"], label["height"]
    seen = sorted((m for m in label["markers"] if m["kind"] in CONTEXT_KINDS and m["in_view"] and m["bbox"]),
                  key=lambda m: m["name"])
    if not seen:
        return "Map markers in view: none."
    parts = [f"{m['name']} ({m['kind']}) [{','.join(str(v) for v in norm_box(m['bbox'], w, h))}]" for m in seen]
    return "Map markers in view: " + "; ".join(parts) + "."


NO_CONTEXT_RATIO = 0.4  # 이 비율은 마커가 보여도 "none" 으로: 지도·마커가 없을 때(탐사)도 물체를 보게 한다


def samples(label, image, rng):
    """모든 질문 앞에 맥락 한 줄을 붙인다"""
    context = context_line(label)
    # 마커 맥락이 있는 장면에서만 물체가 나오는 학습 분포라, "none" 이면 [] 로 답하는 지름길을 배웠다 (지도 없이 탐사하면 물체를 하나도 못 본다).
    if rng.random() < NO_CONTEXT_RATIO:
        context = "Map markers in view: none."
    for sample in plain_samples(label, image, rng):
        # fixtures 는 지도 마커가 없을 때(탐사) 바구니·매트를 찾는 과제다 — 맥락에 답이 있으면 베끼는 법만 배운다
        ctx = "Map markers in view: none." if sample["task"] == "fixtures" else context
        sample["question"] = ctx + "\n" + sample["question"]
        sample["context"] = ctx
        yield sample


def plain_samples(label, image, rng):
    w, h = label["width"], label["height"]
    # 1) 다음 step (엔진 vlm/step) — 데이터 공장이 만든 질문·답 그대로
    for s in label.get("steps", []):
        yield {"image": image, "task": "step", "question": s["question"], "answer": s["answer"],
               "expect": s["expect"], "scene": label["scene"]["type"]}
    # 2) 검출: 보이는 물체 전부 (왼쪽부터)
    objects = sorted(visible_objects(label), key=lambda o: o["bbox"][0])
    detect = [{"category": o["category"], "label": short(o), "bbox": norm_box(o["bbox"], w, h)} for o in objects]
    yield {"image": image, "task": "detect", "question": "List every object you can see on the work mat in JSON.",
           "answer": json.dumps(detect, separators=(",", ":")), "expect": "detect", "scene": label["scene"]["type"]}
    # 3) 바구니·매트 전부 (엔진 vlm/detect 의 fixtures — 지도 없이 탐사해도 회수통 위치를 알게, 자리가 바뀌어도 따라가게)
    shown_fixtures = sorted(({"name": m["name"], "bbox": norm_box(m["bbox"], w, h)} for m in label["markers"]
                             if m["name"] in BIN_WORDS and m["in_view"] and m["bbox"] and m["visible_ratio"] >= MIN_RATIO),
                            key=lambda f: f["bbox"][0])
    yield {"image": image, "task": "fixtures", "question": "List every bin and the work mat you can see in JSON.",
           "answer": json.dumps(shown_fixtures, separators=(",", ":")), "expect": "fixtures", "scene": label["scene"]["type"]}
    # 4) 지도 마커 위치: 바구니·매트 하나
    markers = [m for m in label["markers"] if m["name"] in BIN_WORDS]
    if markers:
        m = rng.choice(markers)
        shown = m["in_view"] and m["bbox"] and m["visible_ratio"] >= MIN_RATIO
        answer = {"name": m["name"], "visible": bool(shown)}
        if shown:
            answer["bbox"] = norm_box(m["bbox"], w, h)
        yield {"image": image, "task": "where", "question": f"Where is the {BIN_WORDS[m['name']]}? Reply in JSON.",
               "answer": json.dumps(answer, separators=(",", ":")), "expect": "where", "scene": label["scene"]["type"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("datasets", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    rng = random.Random(args.seed)
    counts = {}
    with args.out.open("w") as out:
        for root in args.datasets:
            for line in (root / "labels.jsonl").open():
                label = json.loads(line)
                image = str((root / label["image"]).resolve())
                for s in samples(label, image, rng):
                    counts[s["expect"]] = counts.get(s["expect"], 0) + 1
                    out.write(json.dumps(s, ensure_ascii=False) + "\n")
    print(f"[vqa] {sum(counts.values())}개 → {args.out}  {counts}")
    if not any(k in counts for k in ("navigate", "pick", "place", "press", "wait", "done", "fail")):
        print("[vqa] 경고: step 샘플이 없다 — 예전 데이터셋이면 srf_recycling_ws_dataset 로 다시 만든다")


if __name__ == "__main__":
    main()
