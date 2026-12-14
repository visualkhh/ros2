# 웹 Viz — 브라우저로 로봇 보고 다루기

목표: 로봇(실기 pak 또는 시뮬레이터)을 **브라우저 하나로** 보고 명령한다. Pi 에는 화면 프로그램을 올리지 않는다.
PC 에서 게이트웨이(`srf_recycling_ws_viz_web`)가 로봇 SRF 서버(TCP 9000)에 붙고, 브라우저는 이 게이트웨이에 HTTP + WebSocket 으로 붙는다.

```text
브라우저 ──HTTP/WebSocket (:8080, /ws)── srf_recycling_ws_viz_web (PC) ──SRF (TCP :9000)── 로봇 엔진 (pak) / 시뮬레이터
```

왜 이렇게: 로봇 토픽은 SRF 이진 프레임이라 브라우저가 바로 못 읽는다. 게이트웨이가 토픽을 넘겨 주고(프레임 그대로 WebSocket 으로),
브라우저가 못 하는 srf 서비스·액션 호출은 게이트웨이의 RPC 가 대신 한다. 게이트웨이 코어는 srf 의 `srf::viz_web`(`../srf/viz/web/`)이고,
이 폴더는 분리수거 로봇 전용 **플러그인과 RPC** 만 더한다.

## 실행

```bash
./run-viz-web.sh                      # 빌드(./build.sh viz-web) 후 pak.local:9000 에 붙고 http://localhost:8080/
SRF_RECYCLING_WS_VIZ_HOST=10.42.0.203 ./run-viz-web.sh
./stop-viz-web.sh                     # srf_recycling_ws_viz_web 프로세스를 INT → 3 s 뒤 KILL
```

| 환경변수 (`run-viz-web.sh`) | 기본 | 뜻 |
|---|---|---|
| `SRF_RECYCLING_WS_VIZ_HOST` | `pak.local` | 로봇 주소 |
| `SRF_RECYCLING_WS_VIZ_PORT` | `9000` | 로봇 SRF 포트 |
| `SRF_RECYCLING_WS_VIZ_WEB_PORT` | `8080` | 브라우저가 붙는 포트 |
| `SRF_RECYCLING_WS_VIZ_WEB_BIND` | `0.0.0.0` | 받을 주소 (같은 망 다른 기기에서도 열린다) |

남는 인자는 바이너리로 넘어간다. 바이너리 인자: `--robot HOST:PORT` · `--port` · `--bind` · `--token`(로봇과 같은 토큰) · `--www DIR`.
바이너리 자리: `$SRF_BUILD_DIR/viz/web/srf_recycling_ws_viz_web` (Linux `../srf/build/…`, macOS `../srf/build-mac/…` — `paths.sh`).

시뮬레이터와 함께: `./run-simulator-vizweb.sh` (시뮬레이터 :9000 + 웹 :8080, 로그 `/tmp/srf_recycling_ws_simulator_vizweb.log`),
검출기 서버까지: `./run-simulator-vizweb-ai.sh` (정지 `./stop-simulator-vizweb-ai.sh`). `./stop-simulator.sh` 도 웹 Viz 를 같이 끈다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `viz/web/main.cpp` | 플러그인 등록 · 넘길 토픽 · RPC (아래) |
| `viz/web/CMakeLists.txt` | srf 빌드에 `-DSRF_VIZ_WEB_PROJECT_DIR=<이 폴더>` 로 붙는다 (`build.sh` 의 `build_viz_web`) |
| `viz/web/www/plugins/*.js` | 프로젝트 플러그인. srf 코어 `www` 보다 먼저 찾는다 |
| `viz/web/www/meshes` | `engine/description/turtlebot3_manipulation_description/meshes` 로 가는 링크 (3D 로봇 모양) |

## 화면 — 가운데 탭 (view)

| 탭 | 어디서 | 하는 일 |
|---|---|---|
| Map · 3D | srf 코어 (`app.js`) | 2D 지도 · 3D 장면 (로봇 · 레이저 · 경로 …) |
| Map Editor | srf 코어 `mapeditor` | 지도 셀 칠하기 · 저장 |
| **Camera** | `camera.js` | 손목 D435 color · depth 영상, 검출 상자(`object_detector/seen`) 겹쳐 보기, 시야(`camera/fov`) |
| **MoveIt** | `moveit.js` | 팔 목표 자세를 끌어 정하는 화면 |
| **미션-마커** | `mission.js` | 지도 위에 회수통 영역·앞 자리·출발점(`robot_home`)·셀·게이트·탐색 점을 찍어 지도 `markers` 에 저장, 셀 경로 계획·미리보기·이동 |

## 화면 — 오른쪽 패널

| 패널 | 어디서 | 하는 일 |
|---|---|---|
| SLAM / Map | 코어 `slam` | 지도 만들기 · 불러오기 |
| Navigation | 코어 `navigation` | 목표 보내기 · 취소 |
| Teleop | 코어 `teleop` | 손으로 몰기 |
| Diagnostics | 코어 `diagnostics` | 진단 항목 |
| 지도 마커 · 구역 | 코어 `markers` | 마커·구역 편집 |
| 스케줄 | 코어 `scheduler` | 정해진 시각에 action goal |
| Resources | 코어 `resources` | CPU · RAM · 온도 등 |
| **OpenCR** | `opencr.js` | 배터리(3S 9.6–12.6 V 대략 %) · 바퀴 전류·온도 · 가동 시간 · 링크 오류 · LDS-03 상태 (`diagnostics`), 부저 Beep |
| **MoveIt** | `moveit.js` | HOME · STOW 프리셋, Plan · Execute · Cancel, 플래너·컨트롤러 고르기, 궤적 훑기 (`moveit/*` RPC) |
| **Manipulator** | `manipulator.js` | 관절 슬라이더(joint1–4 · 그리퍼), 전체·관절별 토크, E-STOP, 자세 프리셋, 지금 값 복사, 손으로 움직인 팔 녹화(0.1 s 마다 한 줄) |
| **분리수거** | `recycle.js` | 분리수거 · 중지 · 중지하고 처음 위치로, 미션 정책 고르기(`recycle/policies`), VLA 실패 시 처리, 검출 보기, 상태(`recycle/status`), 검출·VLA 줄 |
| **미션** | `mission.js` | 스킬 목록·상태·쓰는 자원(`skills/status`), 스킬 하나 실행(`recycle/start {skill}`) · 중지(`skills/stop`) |
| **Object Detector** | `object_detector.js` | 검출 보기 켜기/끄기, 검출 서버 · 모델 고르기(`object_detector/model`), 요청·통계·마지막 응답 |
| **RealSense** | `realsense.js` | 손목 D435 깊이 가공 (`depth_processor`): 바닥 노이즈 필터 (바닥 평면 맞춤) 켜기 / 끄기 (`depth_processor/set_floor_fit`), 이 장 고친 각 · 높이, 고친 카메라 자세 (`camera/depth/image_rect_raw/process/pose`) |
| **VLA** | `vla.js` | 집기 방식(스크립트 · VLA 서버 · cloude-ai) · 서버 · 모델 고르기(`vla_pilot/model`), 마지막 결과 · 요청 · 통계 |

굵은 것이 이 폴더의 플러그인이다 (`main.cpp` 의 `registry.add`). 코어 플러그인은 `register_core_web_plugins` 로 위 8개를 켠다.

## 게이트웨이가 하는 일 (`main.cpp`)

넘기는 토픽 (코어 기본 토픽에 더해): `arm_status` · `map_name` · `moveit_status` · `moveit_state` · `moveit_target_pose` · `moveit_arm` · `moveit_path` ·
`recycle/status` · `object_detector/seen` · `object_detector/status` · `vla_pilot/status` · `recycling/truth`(시뮬 진실) · `camera/color/image_raw` · `camera/depth/image_rect_raw`.

RPC (브라우저 → 게이트웨이 → 로봇 서비스·액션):

| RPC | 로봇 쪽 |
|---|---|
| `moveit/send_goal` · `moveit/cancel` · `moveit/scrub` | MoveIt 액션 · `move_group/scrub` 서비스 |
| `arm/set_torque` · `arm/set_torque_joints` · `arm/stop` · `arm/reset` · `buzzer` | 같은 이름 서비스 |
| `recycle/start` | `recycle` 액션에 goal (명령 문장 또는 `{skill, …}`) |
| `recycle/stop` · `object_detector/watch` | Trigger 서비스 |
| `nav_cell/plan` · `nav_cell/goto` · `nav_cell/preview` · `nav_cell/cancel` · `recycle/policies` · `skills/stop` · `object_detector/model` · `vla_pilot/model` | JSON 글을 주고받는 서비스 |

웹 Viz 는 AI 서버(검출기 · VLA)에 직접 붙지 않는다. 서버 상태·통계는 로봇 노드가 재서 `*/status` 토픽으로 알린다.
