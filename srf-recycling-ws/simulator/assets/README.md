# 시뮬레이터 텍스처 사진

## 목표

시뮬레이터 카메라(손목 RealSense)에 비치는 물품·바닥·벽·상자가 실물 사진과 같은 모양으로 보이게 한다.
그래야 시뮬레이터 영상으로 만든 학습 데이터(검출기·VLM·VLA)가 실기 카메라 영상에서도 통한다.
그래서 눈에 보이는 모든 면은 직접 찍은 사진에서 잘라 만든 그림을 입힌다.

## 어떻게 불리나

- 코드에서 `photo/<폴더>/<이름>` 으로 텍스처를 찾으면 `simulator/assets/photos/<폴더>/<이름>.png` 를 읽는다
  (`simulator/render/textures.cpp` `photo_texture`, 폴더 위치는 CMake 가 `SRF_RECYCLING_WS_PHOTO_DIR` 로 넣는다 — `CMakeLists.txt`).
- 파일이 없으면 분홍 8×8 그림이 나온다. 시뮬레이터는 그대로 돌지만 그 면이 분홍으로 보여 바로 알아챈다.
- 사진은 저장소에 함께 올린다.

## 폴더와 쓰는 곳

| 폴더 | 텍스처 (`.png`) | 쓰는 곳 | 원본 |
|---|---|---|---|
| `coca-cola-250ml` | `can_wrap` (몸통 한 바퀴) | 캔 몸통 — `simulator/world/items.cpp` `can()` | `orig_front.jpg` `orig_back.jpg` |
| `pokemon-monsterball-soda-220ml` | `pet_wrap` (라벨 있는 병), `pet_bare_wrap` (라벨 뗀 병) | 페트병 5각 몸통 — `items.cpp` `bottle()` | `orig_front.jpg` `orig_back.jpg` `orig_bare.jpg` |
| `namyang-chocoemong-190ml` | `front` `back` `right` `left` | 초코에몽 우유팩 네 옆면 — `items.cpp` `milk_carton()` | `orig_front.jpg` `orig_side.jpg` |
| `namyang-malchaemong-190ml` | `front` `back` `right` `left` | 말차에몽 우유팩 네 옆면 — 같은 곳 | `orig_front.jpg` `orig_side.jpg` |
| `carpet-floor` | `floor` | 바닥 카펫 (0.6 m 마다 반복, 실물처럼 어둡게) — `simulator/world/facility.cpp` | `orig.jpg` |
| `acrylic-wall` | `wall` | 미로 벽판 — `facility.cpp` | `orig.jpg` (`orig_with_floor.jpg` 는 참고용) |
| `cardboard-obstacle` | `big` (넓은 면) `side` (좁은 면) `plain` (위·아래 면) | 골판지 상자 장애물 — `simulator/world/recycling_world.cpp` `add_obstacle_instances()` | `orig_big.jpg` `orig_side.jpg` |
| `apriltag-36h11` | `tag30` `tag31` `tag32` | 수거함 안쪽 뒷벽의 AprilTag (한 변 5.7 cm) — `facility.cpp` | 없음 (tag36h11 그림을 그대로 둔다) |
| `bin` | 없음 | 쓰지 않는다. 수거함은 코드에서 흰 단색 상자다 (`recycling_world.hpp` `BinSpec`) | `orig.jpg` `orig_tag.jpg` (실물 참고용) |

AprilTag 번호 뜻: 30 = 캔, 31 = 페트, 32 = 종이 수거함 (`simulator/world/recycling_world.hpp` `RecyclingLayout::tags`).

## 텍스처 만들기

```
tools/.venv/bin/python simulator/assets/make_textures.py
```

`simulator/assets/make_textures.py` 가 원본 사진(`orig*.jpg`)을 잘라 위 표의 `.png` 를 만든다.

- 자르는 영역은 사진 크기에 대한 비율 `(x0, y0, x1, y1)` 로 적혀 있다. 사진을 새로 찍으면 그 비율만 고친다.
- 캔·페트병: 둥근(5각) 몸통을 정면에서 찍은 사진은 가장자리가 눌려 보인다. 그래서 가로를 각도로 펴서(asin) 앞·뒤 두 장을 이어 한 바퀴 그림을 만든다.
- 페트병: 병 몸통은 투명해야 뒤쪽 라벨·음료가 비친다. 그래서 밝고 색이 없는 곳(뒤 흰 종이가 비친 곳)은 반투명, 색·글씨가 있는 라벨은 불투명으로 알파를 넣는다 (`clear_alpha`).
- 우유팩: 뒷면 사진이 없어 `back` 은 앞면 사진을, `left` 는 오른쪽 옆면 사진을 같이 쓴다.
- AprilTag 그림은 이 스크립트가 만들지 않는다.

## 새 물품·면을 더할 때

1. `photos/<새 폴더>/orig*.jpg` 에 사진을 둔다.
2. `make_textures.py` 에 자르는 줄을 더해 `.png` 를 만든다.
3. 코드에서 `textured("photo/<새 폴더>/<이름>")` (또는 `facility.cpp` 의 `tex(...)`) 로 부른다.
