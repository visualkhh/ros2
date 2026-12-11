# ml/yolo-obb — 회전 상자 검출기 (지금 기본 검출기)

**목표**: 손목 카메라 영상 한 장에서 캔·페트·종이·상자·수거함·AprilTag 를 찾고, **누운 물품은 어느 방향으로 누웠는지**(긴 축 각)까지 안다.
누운 병을 옆에서 쥐려면 방향이 필요하다 → 똑바른 상자 대신 회전 상자(OBB)를 내는 YOLO 를 쓴다.
처음부터 배우지 않고, 항공사진(DOTA)으로 사전학습된 `yolo11s-obb` 에서 우리 클래스로 이어 학습한다.

## 클래스 (17개, `ml/detector/train.py` 의 `CLASSES` 가 정본)

`can/coca_cola_250ml` · `can/crushed_coca_cola_250ml` · `pet/monster_ball_soda_220ml` · `pet/monster_ball_soda_220ml_bare` ·
`paper/choco_emong_190ml` · `paper/matcha_emong_190ml` · `obstacle/cardboard_box` · `bin/can` · `bin/pet` · `bin/paper` ·
`tag/30` · `tag/31` · `tag/32` · `obstacle/gripper` · `paper/crushed_choco_emong_190ml` · `paper/crushed_matcha_emong_190ml` · `pet/crushed_monster_ball_soda_220ml`

순서를 바꾸지 않는다 — 새 클래스는 맨 뒤에 붙인다 (예전 모델의 번호가 그대로 맞게).

## 하는 법

```bash
./ml/yolo-obb/setup.sh     # ml/.venv 에 ultralytics · onnx · onnxslim (torch · numpy 버전은 그대로 묶는다)
ml/.venv/bin/python ml/yolo-obb/convert.py --data artifacts/datasets/data-maker/sim_v3 --out artifacts/datasets/yolo-obb/sim_v3
ml/.venv/bin/python ml/yolo-obb/train.py --data artifacts/datasets/yolo-obb/sim_v3/data.yaml --name sim_v3
```

| 단계 | 하는 일 |
|---|---|
| `convert.py` | `{train,val,test}/labels.jsonl` → Ultralytics OBB 라벨 (클래스 + 네 꼭짓점 0~1). 거르기(보이는 비율 0.3 이상)·각도는 `ml/detector/train.py` 의 것을 그대로 쓴다. 서 있는 것·수거함·태그는 똑바른 상자, 누운 것은 긴 축 θ 로 돈 직사각형. 이미지는 심볼릭 링크 |
| `train.py` | `--model yolo11s-obb.pt` · `--epochs 40` · `--imgsz 640` · `--batch -1`(GPU 메모리에 맞춤) · `patience=10`. **좌우 뒤집기 끔** (`fliplr=0`: 뒤집으면 AprilTag 가 거울상이 되어 번호를 못 읽는다). 끝나면 test 의 mAP50 을 찍고 `best.onnx` 로 내보낸다 |

결과: `artifacts/ml/yolo-obb/runs/<name>/weights/{best.pt,best.onnx}`.

## 검출 서버에 넣기

`train.py` 는 서버 폴더를 만들지 않는다 (YOLO-seg 의 `train.py` 는 만든다). 손으로 이렇게 둔다:

```
artifacts/models/detector/<이름>/        (지금 쓰는 것: yolo_obb_sim_v3 — artifacts/configs/ml/model.json)
  detector.onnx    ← runs/<name>/weights/best.onnx
  classes.json     {"classes": [위 17개], "width": 640, "height": 640, "format": "yolo-obb", "description": "…"}
  test.txt         (선택) key=value 줄 — /models 의 metrics 로 보인다
```

서버(`tools/detector.py` `_answer_obb`)는 letterbox(비율 유지 + 회색 띠)로 넣고, 점수 0.4 이상을 고르고, 같은 클래스끼리 바깥 상자 IoU 0.5 로 겹친 것을 지운다 (회전 IoU 아님). 답의 물체마다 `bbox` (회전 상자의 바깥 상자, 0~1000) · `angle` (긴 축, 화면 x 축에서 아래로 +, −90~90°) · `angle_confidence` (길쭉할수록 1 에 가깝다).
