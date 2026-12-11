# 지도 (`artifacts/maps/`)

## 목표

로봇이 자기 위치를 맞추고 길을 찾는 데 쓰는 **격자 지도**와, 미션이 찾아가는 **이름 붙은 자리(마커)·구역**을
지도 하나당 폴더 하나에 함께 둔다. 지도와 마커가 같은 좌표계(`map`)에 같이 있어야 "캔 수거함 앞으로 가라" 같은
미션이 지도만 바꿔 끼워도 맞는 자리로 간다.

## 폴더 구조

```
artifacts/maps/
├── map.json              마지막으로 쓴 지도 (이름 · 마지막 위치)
├── recycling_facility/   기본 지도 (프로젝트 3 분리수거 미로)
│   ├── map.yaml          ROS map_server 형식 (image, resolution, origin, thresholds)
│   ├── map.pgm           P5 8비트 그림 (벽 0, 빈 곳 254, 모름 205)
│   └── markers.yaml      마커·구역 (없으면 지도만 열리고 경고 로그가 남는다)
└── <다른 지도>/          같은 구조
```

`map.yaml`·`map.pgm` 은 ROS map_server/map_saver 와 같은 형식이라 서로 주고받을 수 있다.

## 시뮬레이터가 켤 때 고르는 지도

`simulator/main.cpp` 가 엔진(`engine/engine.cpp`)의 `map_catalog` 노드에 넘긴다.

| 방법 | 고르는 지도 | 위치 |
|---|---|---|
| (옵션 없음) | `map.json` 의 마지막 지도, 그 폴더가 없으면 `recycling_facility` | 지도의 `role: start` 마커 + 시뮬레이터가 3초 뒤 진짜 출발 자리 (0.55, 0.55, 0°) 를 `initialpose` 로 |
| `--map NAME` | `artifacts/maps/NAME/` | 위와 같다 |
| `--no-map` | 불러오지 않는다 | 없음 |
| `--slam` | 불러오지 않고 새로 그린다 (cartographer `mapping` 모드) | 시뮬레이터가 `initialpose` 를 보내지 않는다 |

시뮬레이터는 `map.json` 에서 지도 이름만 이어 받고 위치는 받지 않는다(`restore = map`).
켤 때마다 로봇이 출발 자리에 다시 놓이기 때문이다. 실기는 꺼질 때 자리에 그대로 있으므로 위치까지 이어 받는다(`map_and_pose`).

`map.json` 형식 (지도를 불러오거나 저장할 때, 로봇이 5 cm·3° 넘게 움직일 때 `map_catalog` 가 고쳐 쓴다):

```json
{"map":"recycling_facility","pose":{"x":0.52,"y":0.75,"yaw":-0.57,"frame":"map"},"pose_source":"tracked","updated":"2026-12-07 07:20:09"}
```

## 불러오기 · 저장 (서비스)

`map_catalog` 노드 (srf 저장소 `engine/core/nodes/map/map_catalog.cpp`) 가 이 폴더를 관리한다. 웹 viz 의 지도 편집기 (srf 저장소 `viz/web/www/plugins/mapeditor.js`) 와 미션 패널 (`viz/web/www/plugins/mission.js`) 이 이 서비스를 부른다.

| 서비스 | 하는 일 |
|---|---|
| `map_catalog/load_map` | 폴더의 `map.yaml` 을 열고, 위치 추정을 `localization` 으로 돌리고, `markers.yaml` 을 `map_marker` 에 올리고, `role: start` 마커 자리를 `initialpose` 로 알린다 |
| `map_catalog/save_map` | 지금 지도를 `map.yaml`·`map.pgm` 으로, 지금 마커·구역을 `markers.yaml` 로 저장한다. 이름을 비우면 `map_YYYYMMDD_HHMMSS` |
| `map_catalog/delete_map` · `unload_map` | 지우기 · 내리기 |
| `map_catalog/get_map_image` · `put_map_image` | 지도 그림을 주고받는다 (지도 편집) |
| `map_catalog/set_slam_mode` | SLAM 모드 바꾸기 |

토픽: `map_list` (폴더 목록) · `map_name` (지금 지도) · `map_status` (상태 글).

## 기본 지도 `recycling_facility`

시뮬레이터 미로 (2.4 × 2.0 m, `simulator/world/recycling_world.hpp` `RecyclingLayout`) 의 지도다.

- 해상도 0.05 m, 68 × 60 칸, 원점 (−0.5, −0.5) → 미로 둘레 0.5 m 까지 덮는다.
- 시뮬레이터의 진실 지도 (`RecyclingWorld::truth_map()`, `simulator/world/recycling_world.cpp`) 와 같은 규칙이다:
  - 벽 · 기둥 · 수거함 벽처럼 **움직이지 않는 것**만 벽으로 칠한다. 벽판(1.2 cm)이 칸(5 cm)보다 얇아도 빠지지 않게, 칸에 조금이라도 걸치면 칠한다.
  - 높이 5 cm 이하 (수거함 입구 턱 2.5 cm) 는 칠하지 않는다. 라이다(높이 12.2 cm)도 못 보기 때문이다.
  - 골판지 상자 장애물과 물품은 넣지 않는다. 장면마다 자리가 바뀌기 때문이다.
  - 미로 안은 빈 곳, 바깥은 모름.

### 마커 (`markers:`)

| 이름 | kind | 자리 (m) | 뜻 · 쓰는 곳 |
|---|---|---|---|
| `robot_home` | `home` | (0.55, 0.55), 0° | 출발 자리 (`role: start`). 지도를 열 때 `initialpose` 로 쓰고, "처음 위치로" 명령이 돌아간다 (`engine/nodes/mission/mission_manager.cpp`) |
| `search_1` ~ `search_13` | `search` | 미로 곳곳 | 물품을 찾아 돌 자리. 번호 순서대로 들른다 (`mission_manager.cpp` `search_route`) |
| `bin_30_approach` | `approach` | (1.85, 0.5), 0° | 캔 수거함 앞에 설 자리 (`role: bin_approach`, `tag: 30`, `category: can`) |
| `bin_31_approach` | `approach` | (1.85, 1.0), 0° | 페트 수거함 앞 (`tag: 31`, `category: pet`) |
| `bin_32_approach` | `approach` | (1.85, 1.5), 0° | 종이 수거함 앞 (`tag: 32`, `category: paper`) |

`approach` 마커는 미션이 물품을 넣으러 갈 때 `role: bin_approach` 와 `category` 로 찾는다 (`mission_manager.cpp` `deliver`).

### 구역 (`zones:`)

| 이름 | kind | 모양 | 뜻 · 쓰는 곳 |
|---|---|---|---|
| `cell_1` ~ `cell_9` | `cell` | 상자 (3 × 3 칸으로 미로를 나눈다) | 길 찾기가 칸 단위로 경로를 짠다 (`engine/nodes/nav/nav_cell_planner.cpp`). 검출기는 어느 칸에도 (둘레 25 cm 까지) 들지 않는 물체를 벽 너머로 보고 버린다 (`engine/nodes/detect/object_detector.cpp`) |
| `gate_1` ~ `gate_10` | `gate` | 선 (두 점) | 이웃한 칸 사이의 통로. 칸에서 칸으로 넘어갈 때 지나는 선 (`nav_cell_planner.cpp`) |
| `bin_30` · `bin_31` · `bin_32` | `bin` | 상자 0.19 × 0.24 × 0.25 m, 가운데 (2.2, y, 0.125) | 수거함 자리 (`tag`, `category`). 미션이 넣을 자리·높이로 (`deliver`), 검출기가 수거함 판단에 쓴다 |

## `markers.yaml` 형식

```yaml
markers:
  - name: bin_30_approach
    kind: approach
    frame_id: map
    position: [1.85, 0.5, 0]
    orientation: [0, 0, 0, 1]          # 사원수 x, y, z, w
    properties: {role: bin_approach, tag: 30, category: can}
zones:
  - name: cell_1
    kind: cell
    frame_id: map
    shape: box                          # box: position·orientation·size 로
    position: [0.41, 0.3333, 0]
    orientation: [0, 0, 0, 1]
    size: [0.82, 0.6667, 0]
  - name: gate_1
    kind: gate
    frame_id: map
    shape: path                         # path: polygon 의 점들 (gate 는 두 점)
    polygon: [[0.444, 1.558], [0.447, 1.142]]
```

단위는 m, rad. `properties` 는 문자열 키·값이다.

## 진실 지도를 다시 뽑기

```
./build.sh simulator
$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_snapshot --export-map DIR   # 빌드 폴더: 맥 build-mac/, 리눅스 build/ (paths.sh)
```

`simulator/tools/snapshot.cpp` 가 `truth_map()` 을 `DIR/map.yaml`·`DIR/map.pgm` 으로 쓰고, **빈** `DIR/markers.yaml` 을 쓴다.
`recycling_facility` 에 바로 뽑으면 마커·구역이 지워지므로, 다른 폴더에 뽑은 뒤 그림만 옮긴다.

## 다른 지도 폴더

| 폴더 | 크기 | 비고 |
|---|---|---|
| `map_20261120_*` · `map_20261123_*` | 91×128 ~ 365×319 칸 (0.05 m) | 마커 없음 |
| `map_20261129_190536` · `map_20261129_231544` | 500×300 칸 (25 × 15 m), 원점 (−0.5, −0.5) | 마커가 있지만 지금 미로에 없는 자리 이름이다 |

이 폴더들은 지금 미로 (2.4 × 2.0 m) 와 크기가 맞지 않아 기본으로 쓰지 않는다. `--map` 으로 고를 때만 열린다.
