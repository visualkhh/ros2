# ml — 모델을 만드는 쪽 (데이터 → 학습 → 평가 → ONNX)

로봇이 쓰는 AI 는 3층이다. 이 폴더는 그 모델을 **만드는** 쪽이고, 모델을 **쓰는** 쪽(프롬프트 조립·검증·재시도·실행)은 엔진 노드다.
전체 구조는 [documents/ai-redesign.md](../documents/ai-redesign.md), 개념은 [CONCEPTS.md](CONCEPTS.md).

| 층 | 하는 일 | 모델 | 학습 | 문서 |
|---|---|---|---|---|
| LLM | 사람 문장 → **task 목록** | Ollama `gemma3:4b` (바꿀 수 있음) | 안 한다 (어휘 + 예시 + JSON 스키마 강제) | [llm/](llm/README.md) |
| VLM | 영상 + task + 로봇 상태 → **다음 step 목록**, 보이는 물체 검출 | SmolVLM2-256M + LoRA | 한다 (최신 v6) | [vlm/](vlm/README.md) · [VLM.md](vlm/VLM.md) |
| VLA | step + 영상 + 깊이 + 관절·바퀴 상태 → **행동 벡터 8 스텝** | 얼린 VLM 특징 + 작은 헤드 | 한다 (최신 v5-vlm5) | [vla/](vla/README.md) · [VLA.md](vla/VLA.md) · [teacher.md](vla/teacher.md) |

`coordinator`(엔진)가 세 층을 부르고 검증·재시도·재계획을 한다. 모델이 아니다.

```
사람 말 ─ prompt_input ─ coordinator ┬─ llm/plan    : 말 + 영상 + 상황 + 지난 job        → task 목록
                                     ├─ vlm/step    : task + 영상 + 로봇 상태 + 이력     → step 목록 (첫 것만 실행, 매번 다시)
                                     ├─ vla/execute : step + 영상 + 깊이 + 관절·바퀴     → 행동 청크 (4 Hz)
                                     └─ Nav2 · MoveIt · 부저 · 스케줄 · 탐사 …            (모델이 필요 없는 것)
```

세 모델은 PC 의 서버 `tools/{llm,vlm,vla}_server.py` 에서 돈다. 서버는 **프록시**다 — 모델을 돌리고 모델 목록·교체만 한다.
로봇(Pi)과 엔진은 HTTP 로 붙는다. 서버는 요청·응답 전부를 `artifacts/logs/{llm,vlm,vla}_server.log` 에 남긴다.

## 폴더

| 폴더 | 내용 |
|---|---|
| `common/` | `smol.py`(SmolVLM2 로드·생성), `report.py`(학습 보고서 metrics.csv · report.html) — VLM·VLA 공통 |
| `llm/` | 문서만 (학습 없음) |
| `vlm/` | `vqa.py`(라벨 → 질문·답), `train.py`, `evaluate.py`, `export_onnx.py` |
| `vla/` | `data.py`(상태·행동 벡터), `features.py`(얼린 VLM 특징), `train.py`, `evaluate.py`, `export_onnx.py`, `teacher.json`(조교 파라미터) |

데이터 공장은 시뮬레이터 쪽이다: `simulator/tools/dataset.cpp`(VLM), `simulator/tools/vla_demos.cpp`(VLA 조교).
`ml/` 은 시뮬레이터 코드를 링크하지 않고 결과 파일만 읽는다.

## 한 번에 돌리기

공통 환경은 `ml/.venv` 하나 (`./ml/setting-venv.sh` 가 CUDA/CPU 자동 선택). 장치는 CUDA → MPS → CPU 로 자동 fallback.

| 하는 일 | 스크립트 | 결과 |
|---|---|---|
| VLM 데이터 | `./ml/make-vlm-data.sh` | `artifacts/datasets/vlm/<VERSION>/{train,val,test}[.jsonl]` |
| VLM 학습 → test → ONNX | `./ml/train-vlm.sh` | `artifacts/ml/vlm/runs/<VERSION>/{merged,onnx,test.txt,report.html}` |
| VLA 시범 | `./ml/make-vla-data.sh` | `artifacts/datasets/vla/<VERSION>/` |
| VLA 특징 → 학습 → test → ONNX | `./ml/train-vla.sh` | `artifacts/ml/vla/runs/<VERSION>/{head.pt,onnx,test.txt}` |
| 둘 다 | `./ml/train-pipeline.sh` | 위 순서대로 |

환경변수로 설정한다 (`--help` 에 목록): `VERSION`, `VLM_EPOCHS`, `VLM_TRAIN_COUNT`, `VLA_EPISODES`, `VLM_MODEL`(VLA 특징을 뽑을 VLM), `FORCE=1`(데이터 다시 생성) …
**학습 전에 AI 서버를 멈춘다** (`./stop-ai-servers.sh`) — GPU 메모리를 같이 쓴다. VLM 을 다시 학습하면 VLA 특징도 다시 뽑아 헤드를 다시 학습한다.

## 산출물 위치

| 폴더 | 무엇 |
|---|---|
| `artifacts/datasets/{vlm,vla}/<VERSION>/` | 생성한 학습 데이터 (입력) |
| `artifacts/ml/{vlm,vla}/runs/<VERSION>/` | 학습 결과: 체크포인트, 로그, 보고서, merged, ONNX, test.txt |
| `artifacts/models/{vlm,vla}/<이름>/` | **서버가 읽는 배포용 최종 모델** (ONNX). runs 의 onnx 를 링크/복사한다 |
| `artifacts/logs/` | 서버 로그 (`llm_server.log` · `vlm_server.log` · `vla_server.log`) |

## 로봇(Pi)에 올리기

로봇(Pi)에는 **엔진만** 올린다. 모델은 PC 서버에서 돌고 엔진이 HTTP 로 붙는다.

```bash
# Pi (/home/pak/ros2): 사람이 git pull 한 뒤 — srf 는 접근 권한이 없으면 PC 에서 rsync 로 넣는다
rsync -a --exclude build --exclude .git srf/ pak@pak.local:/home/pak/ros2/srf/
ssh pak@pak.local 'cd /home/pak/ros2/srf-recycling-ws && ./build.sh robot'     # srf_recycling_ws_real 만 (Pi 는 2 jobs, 오래 걸린다)
# 엔진이 PC 서버를 보게 (PC 의 IP; ./run-ai-servers.sh 가 마지막에 출력해 준다)
export SRF_RECYCLING_WS_OLLAMA_URL=http://<PC-IP>:8767 SRF_RECYCLING_WS_VLM_URL=http://<PC-IP>:8766/query SRF_RECYCLING_WS_VLA_URL=http://<PC-IP>:8765/act
```
모델 파일(`artifacts/models/{vlm,vla}/<이름>`)은 PC 서버만 읽는다. **Pi 에는 복사할 필요가 없다** (ONNX 는 PC GPU 에서 돌고 Pi 의 엔진은 HTTP 로 묻기만 한다).

## 서버 실행

```bash
./run-ai-servers.sh      # llm :8767 · vlm :8766 · vla :8765   (정지 ./stop-ai-servers.sh, 상태 ./status-ai-servers.sh)
SRF_RECYCLING_WS_VLM_NAME=v6-onnx SRF_RECYCLING_WS_VLA_NAME=v5-onnx ./run-ai-servers.sh   # 쓸 모델 폴더 이름
./run-simulator-vizweb.sh [--no-map --slam]   # 시뮬레이터 + 엔진 + viz-web (AI 패널에서 모델을 바꾼다)
```

세 서버 모두 페이지(`http://PC:<포트>/`)와 엔진 서비스(`llm/model` · `vlm/model` · `vla/model`)로 **실행 중에 모델을 바꿀 수 있다**.

## 지금 상태 (2026-12-01)

| 모델 | 점수 (test, 학습에 안 쓴 장면) |
|---|---|
| VLM v6 | JSON 100 % · 다음 step 88.9 % · navigate 98.4 · pick 83.1 · place 100 · wait 60.8 · bbox IoU≥0.5 1.9 % · 검출 정밀도/재현율 4.0/4.7 % |
| VLA v5-vlm5 | 관절 오차 0.073 rad · 그리퍼 열림/닫힘 일치 96.4 % · 부저 98.8 % (한 스텝 행동 오차) |

- 엔진 기본은 `step_policy=rule` — step 은 규칙(`ai::rule_steps`)이 고르고 VLM 은 물체 검출만 한다. 시드 2개로 돌려 본 결과 규칙·모델 모두 캔 4개 중 0개 성공이었고, 모델은 더 느렸다 ([CONCEPTS.md §5](CONCEPTS.md)). 병목은 pick 과 검출·위치다.
- bbox 는 믿지 못한다. 물체 3D 위치는 깊이 덩어리로 구하고 bbox 는 "어느 덩어리인지" 고르는 데만 쓴다.
- VLA 점수는 닫힌 루프 성공률이 아니다. 런타임의 기본 접근은 결정적 어댑터, 마지막 집기·놓기는 스크립트 IK 다.
- 시뮬 점수는 실물에 합산하지 않는다. 실물 사진 평가 세트는 없다.
