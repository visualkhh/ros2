# 시뮬레이터 텍스처 사진

`photos/<폴더>/<이름>.png` 가 `photo/<폴더>/<이름>` 텍스처로 불린다 (`render/textures.cpp`, CMake `SRF_RECYCLING_WS_PHOTO_DIR`).
없으면 분홍 8x8 이 나온다 — 시뮬레이터는 돌지만 물체·바닥·벽이 분홍/단색이 된다.

저장소에는 **AprilTag(`apriltag-36h11`)만** 올린다. 나머지는 실제 제품·방을 찍은 사진이라 (상표 저작권, 사람이 비친 사진) 올리지 않았다.
필요한 폴더: `coca-cola-250ml` `namyang-chocoemong-190ml` `namyang-malchaemong-190ml` `pokemon-monsterball-soda-220ml` `carpet-floor` `acrylic-wall` `cardboard-obstacle` `bin`
각 폴더의 `make_*.py` 가 원본 사진에서 텍스처 png 를 만든다 (원본은 폴더에 직접 둔다).
