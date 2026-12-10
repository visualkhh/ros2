#!/usr/bin/env python3
"""labeler 라벨(<세션>/labels.jsonl) → ml/detector/train.py 데이터셋 (<out>/{train,val,test}/labels.jsonl).

  data-maker/labeler/.venv/bin/python data-maker/labeler/export.py \
      --session artifacts/data-maker/session_20261204_162317 [다른 세션 ...] \
      --out artifacts/datasets/data-maker/v1

- 기본은 사람이 검수한 사진(source=labeler)만 내보낸다. --all 이면 자동·복사 그대로(source=auto)도 넣는다.
- 한 스텝 안 사진은 거의 같아서 사진 단위로 나누면 val/test 가 train 을 베낀다 → 스텝 단위로 나눈다
  (세션 안 스텝 순번 % 10 == 8 → val, == 9 → test, 나머지 train).
- image 는 절대 경로로 쓴다 (train.py 는 폴더 / image 로 연다).
- 물체 필드는 그대로 옮긴다: "polygon" (보이는 윤곽, 원본 px) 이 있으면 ml/yolo-seg/convert.py 가 쓰고, 없으면 (실기) bbox 만.
"""
import argparse
import json
from pathlib import Path


def split_of(phase_index: int) -> str:
    return {8: "val", 9: "test"}.get(phase_index % 10, "train")


def export(sessions, out: Path, include_auto: bool) -> dict:
    rows = {"train": [], "val": [], "test": []}
    for session in sessions:
        session = Path(session).resolve()
        labels = [json.loads(line) for line in (session / "labels.jsonl").open(encoding="utf-8") if line.strip()]
        phases = sorted({row["image"].split("/", 1)[0] for row in labels})
        for row in labels:
            if row.get("source") == "auto" and not include_auto:
                continue
            if not (session / row["image"]).is_file():  # 지운 사진의 라벨이 남아 있으면 train.py 가 죽는다
                continue
            split = split_of(phases.index(row["image"].split("/", 1)[0]))
            rows[split].append({**row, "image": str(session / row["image"])})
    for split, items in rows.items():
        (out / split).mkdir(parents=True, exist_ok=True)
        with (out / split / "labels.jsonl").open("w", encoding="utf-8") as stream:
            for item in items:
                stream.write(json.dumps(item, ensure_ascii=False) + "\n")
    return {split: len(items) for split, items in rows.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session", nargs="+", required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--all", action="store_true", help="검수 안 한 자동·복사 라벨도 넣는다")
    args = parser.parse_args()
    counts = export(args.session, args.out, args.all)
    gripper = sum(
        1 for split in counts for line in (args.out / split / "labels.jsonl").open(encoding="utf-8")
        for obj in json.loads(line)["objects"] if obj["variant"] == "obstacle/gripper"
    )
    print(f"[export] {args.out}: train {counts['train']} · val {counts['val']} · test {counts['test']} 장 · 그립퍼 박스 {gripper}")
    if not counts["train"]:
        print("[export] 경고: train 이 비었다. labeler 에서 Enter(검수)로 저장했는지, 또는 --all 을 확인한다.")


if __name__ == "__main__":
    main()
