# 시뮬레이터 텍스처 사진

`photos/<폴더>/<이름>.png` 가 `photo/<폴더>/<이름>` 텍스처로 불린다 (`render/textures.cpp`, CMake `SRF_RECYCLING_WS_PHOTO_DIR`).
없으면 분홍 8x8 이 나온다 — 시뮬레이터는 돌지만 물체·바닥·벽이 분홍/단색이 된다.

사진은 직접 찍은 것이고 저장소에 함께 올린다 (없는 PC 에서는 분홍으로 보인다).
필요한 폴더: `coca-cola-250ml` `namyang-chocoemong-190ml` `namyang-malchaemong-190ml` `pokemon-monsterball-soda-220ml` `carpet-floor` `acrylic-wall` `cardboard-obstacle` `bin`
각 폴더의 `make_*.py` 가 원본 사진에서 텍스처 png 를 만든다 (원본은 폴더에 직접 둔다).
