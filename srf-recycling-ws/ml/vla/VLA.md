# VLA — step → 행동 벡터

VLA 는 **강화학습이 아니라 모방학습(behavior cloning)** 이다. 시뮬레이터 안의 스크립트 조교(teacher)가 진실값으로 만든 행동을 그대로 따라 하도록 작은 헤드를 학습한다.
VLM 과의 차이: VLM 은 "무엇을 할지"를 글로 내고, VLA 는 "지금 0.25 초 동안 바퀴·팔을 어떻게 움직일지"를 숫자로 낸다.

## 1. 엔진에서 하는 일

`vla/execute` (goal `{"step", "instruction"?}`, feedback 4 Hz): coordinator 가 VLM 이 고른 step(pick · place · press)을 넘기면 vla 노드가
4 Hz 로 관측을 PC 의 `tools/vla_server.py`(:8765 `/act`)에 보내고 앞으로 **8 스텝**(2 초) 행동 묶음을 받아 실행한다.
지시문은 step 에서 `ai::vla_instruction` 이 만든다 (학습 데이터와 글자까지 같다). `vla/stop` 으로 멈춘다. 서버 로그 `artifacts/logs/vla_server.log`.

- **모델 밖 안전**: 출력은 언제나 후보다. vla 노드가 속도·관절 한계로 자르고, 앞 라이다 0.10 m 안이면 전진을 멈춘다. 접근 중에는 충돌 감시(`collision_monitor`)를 `ignore_topics=[cmd_vel_vla]` 로 끈다 (목표 자체를 장애물로 보고 세워서).
- **현재 런타임의 실제 분담**: 바퀴 접근은 결정적 어댑터가 덮어쓰고, 마지막 집기·놓기는 스크립트 IK 가 맡는 부분이 있다. 학습한 헤드를 닫힌 루프로 시험한 적은 없다 (§6).
- pick 끝에는 흔들어서 쥐고 있는지 확인하고(`held`), 놓쳤으면 실패로 돌려보내 VLM 이 다시 고르게 한다. 쥔 채 이동할 때 팔은 위로 올린다.
- 모델 교체: `vla/models` · `vla/model` · viz 패널 · 서버 페이지. 헤드만 바뀌고 VLM 특징 추출기는 그대로.

## 2. 입력과 출력

**출력** (스텝마다 9개 × 청크 8): `v`(m/s) · `w`(rad/s) · `j1..j4`(rad, 절대 목표) · `gripper`(m, 0.019 열림 ~ −0.005 닫힘) · `buzzer`(0/1) · `arm_speed`(rad/s). 실기 `OpenCrDevice` 명령과 1:1.

**입력**
| 입력 | 어디서 |
|---|---|
| 지시 문장 + RGB | step → `vla_instruction`, D435 color 424×240 |
| 깊이 | 16UC1 mm → 32×24 격자(768) |
| 상태 29개 (순서 고정, `data.py`) | odom v·w · 팔 위치 j1-4·그리퍼 · 팔 속도 ×5 · 팔 전류 ×5 · 손끝 x,y,z,하향각,yaw · 앞 장애물 거리 · 대상 xyz · 바구니 xyz |

전류는 쥐었나·걸렸나를 알려 준다 (시뮬레이터에서 그리퍼가 쥐면 0.05 → 0.45). 대상 xyz 는 VLM 검출 → 깊이 덩어리 → TF → base_link 이고, 바구니 xyz 는 지도 마커 → TF 다.
넣지 않는 것: map/odom 자세(로봇 기준 상대 위치면 충분), 카메라→base TF(고정), 모터 온도·에러(안전 계층).

## 3. 구조 — VLM 을 얼리고 헤드만 학습

```
RGB + 지시 ─▶ [얼린 SmolVLM2 (ml/vlm 의 merged)] ─▶ 마지막 토큰 hidden 576 ┐
깊이 격자 768 ──────────────────────────────────────────────────────────────┼─▶ LayerNorm(576+29+128) → 384 → 384 → 8×9
상태 29 (정규화) ───────────────────────────────────────────────────────────┘
```

- VLM 가중치를 고치지 않는다. `features.py` 가 스텝마다 VLM 특징(576)과 깊이 격자를 미리 계산해 회차마다 `features.npz` 에 두고, 학습은 이 특징으로 작은 헤드만 돌린다 (CPU 로도 빠르다, 추론은 수 ms).
- **VLM 을 다시 학습하면 특징이 달라진다.** 특징을 다시 뽑아 헤드를 다시 학습한다 (`features.npz` 는 VLM 경로로 구분된다). VLM v4 특징과 v5 특징에서 점수가 거의 같았다 (0.076 → 0.073 rad).
- 손실: 연속값은 smooth L1, 부저는 BCE. 입출력은 물리 범위로 정규화한다.

## 4. 시범 데이터 — 조교

`simulator/tools/vla_demos.cpp` (`srf_recycling_ws_vla_demos`, 헤드리스, ≈4 s/회). 조교가 진실값으로 닫힌 루프 제어를 하며 4 Hz 마다 관측·행동을 기록한다.
명령은 실기와 같은 `OpenCrDevice`(SimulatorOpenCr)로, 영상은 `SimulatorRealSense` 로 내서 엔진이 받는 값과 같은 형식이다. 팔 충돌·쥐기·놓기·낙하·바구니 판정은 시뮬레이터 물리 그대로.
조교 파라미터와 단계는 **[teacher.md](teacher.md)** (`teacher.json`).

| 회차 | 단계 |
|---|---|
| pick | reach(팔 앞으로 뻗기) → approach → pregrasp → descend → close → lift → **shake**(흔들어 확인) → carry |
| place | (접은 팔·쥔 채 시작) approach → over_bin → open → retreat |
| press | above_press → press → release → retreat |

- 무작위: 장면·대상 종류·물품 수·누움/섬·방해물·사람·지게차·시작 위치/방향·팔 시작 자세, 대상 위치 추정 오차(편향 + 잡음).
- DART(`--dart`): 일부 회차는 스텝의 30 % 에서 실행 행동에 잡음을 넣고 라벨은 깨끗한 행동으로 둔다 → 틀어졌을 때 되돌아오는 법.
- 출력: `episodes.jsonl`(회차 요약) + `episodes/<번호>_<종류>/{rgb/*.jpg, depth/*.png, steps.jsonl}`. `steps.jsonl` 한 줄 = `state`(입력) · `action`(정답) · `truth`(채점용) · `phase`.
- v5: 200 회차 → 성공 144 (pick 87 · place 50 · press 7), 실패 56 (place `stuck` 35 · press `stuck` 12 · pick `ik` 6 · `stuck` 3). 학습에는 성공만 쓴다 — **press 7회는 적다**. 위치 `artifacts/datasets/vla/v5/` (1.2 GB).

## 5. 학습 · 평가 · 내보내기

```bash
VERSION=v5 VLM_MODEL=artifacts/ml/vlm/runs/v5/merged ./ml/train-vla.sh    # 시범(없으면 생성) → 특징 → 학습 → test → ONNX
```
- 회차 단위로 train/val/test 80/10/10 분할(이름 해시)해서 같은 회차의 비슷한 프레임이 양쪽에 섞이지 않는다. val 손실이 가장 좋은 `head.pt` 를 고르고, **test 는 마지막에만** 쓴다.
- `evaluate.py`: v·ω·관절·그리퍼 오차, 그리퍼 열림/닫힘·부저 일치, phase 별 관절 오차. `export_onnx.py`: `vla_head.onnx`(물리 단위 출력) + `vla_head.json`(순서·정규화).

## 6. 결과 (test 회차, 한 스텝 행동 오차)

| 실행 | test 스텝 | 관절 오차 | 그리퍼 일치 | 부저 일치 | 비고 |
|---|---|---|---|---|---|
| v3 | 633 | 0.087 rad | 98.3 % | 98.3 % | 예전 조교 |
| v4 | 477 | 0.099 | 98.1 | 98.1 | |
| v5 | 1110 | 0.076 | 96.1 | 98.6 | 새 조교(뻗기·흔들기) + VLM v4 특징 |
| **v5-vlm5** | 1110 | **0.073** | 96.4 | 98.8 | VLM v5 특징. 배포 중 (`artifacts/models/vla/v5-onnx`) |

v5-vlm5 phase 별 관절 오차: reach 0.088 · approach 0.053 · pregrasp 0.077 · descend 0.095 · close 0.091 · lift 0.076 · shake 0.093 · carry 0.085 · over_bin 0.070 · retreat 0.049.
점수가 다른 데이터·조교에서 나온 것은 서로 비교하지 않는다.

## 7. 알고 있는 한계

- **닫힌 루프로 시험한 적이 없다.** 위 점수는 한 스텝 행동이 조교와 얼마나 같은가이고, 헤드로 pick 을 시켜 성공률을 잰 적이 없다. 조교를 정책으로 바꿔 끼워 채점하는 것이 다음 일이다.
- 조교 place 의 약 절반이 `over_bin` 에서 막힌다(`stuck`). 학습 데이터에서 성공 회차만 쓰므로 place 샘플이 적다. press 는 7 회뿐이다.
- VLM 이 대상 위치를 몇 cm 틀리게 준다 (깊이 덩어리 추정 오차 7~9 cm). 시범에는 이 오차를 일부러 넣었다.
- 실기 "쥐었나"는 그리퍼 열림 문턱 하나다 (전류도 같이 보게 고칠 것). 실물 시연(텔레옵) 데이터 없음.
