# 시뮬레이터 텍스처 사진

`photos/<폴더>/<이름>.png` 가 `photo/<폴더>/<이름>` 텍스처로 불린다 (`render/textures.cpp`, CMake `SRF_RECYCLING_WS_PHOTO_DIR`).
없으면 분홍 8x8 이 나온다 — 시뮬레이터는 돌지만 물체·바닥·벽이 분홍/단색이 된다.

사진은 직접 찍은 것이고 저장소에 함께 올린다 (없는 PC 에서는 분홍으로 보인다).
필요한 폴더: `coca-cola-250ml` `namyang-chocoemong-190ml` `namyang-malchaemong-190ml` `pokemon-monsterball-soda-220ml` `carpet-floor` `acrylic-wall` `cardboard-obstacle` `bin`
원본 사진은 각 폴더의 `orig*.jpg` (가로세로 절반으로 줄여 저장). 텍스처는 `tools/.venv/bin/python simulator/assets/make_textures.py` 로 만든다 (자르는 비율은 그 스크립트에). 회수통(`bin`)은 시뮬레이터에서 흰 단색이라 사진은 참고용이다.
