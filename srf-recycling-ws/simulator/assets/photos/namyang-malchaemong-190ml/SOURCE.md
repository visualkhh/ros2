# 남양 말차에몽 190ml 카톤 사진

| | |
|---|---|
| 용도 | 시뮬레이터 종이류 우유팩(말차에몽)의 면별 텍스처 (`photo_3q.jpg` · `label_flat.jpg` → `../namyang-chocoemong-190ml/make_carton_textures.py .` → `front/right/back/left.png`) |
| 출처 | https://company.namyangi.com/ko/brand/prd/detail?prdSn=360 (제품 "말차에몽 T/P", 용량 190ml) |
| 이미지 | 제품 사진(640x640, 사선 컷) · 제품 상세의 "표시사항"(로고·영양정보) 평면 그림의 일부 |
| 받은 날 | 2026-12-02 |

초코에몽(`prdSn=46`)과 **같은 촬영 구도**라 사진 윤곽이 화소 단위로 같다 — 면을 펴는 모서리 좌표와 표시사항 잘라내기 위치를 그대로 썼다.
이용 범위·치수·면 구성의 주의는 `../namyang-chocoemong-190ml/SOURCE.md` 와 같다 (사진·로고·캐릭터 권리는 남양유업㈜와 캐릭터 저작권자; 연구용으로만; 공개·배포 전에 제거 또는 허락).
치수는 초코에몽 실측을 그대로 썼다 (말차에몽을 따로 재지 않았다).

## 실물 사진 (2026-12-02, 사용자 촬영)
- `real_front.jpg`(넓은 면 50 mm) · `real_side.jpg`(좁은 면 37 mm, 바코드·표시사항) — 사용자가 직접 찍은 사진이다.
- `make_real_textures.py` 가 원근 보정해 `front.png` · `right.png` · `left.png` 를 만든다. `back.png` 는 카탈로그 사진 기준 (뒷면 실물 사진 없음).
- 좁은 면 사진이 한 장이라 right/left 가 같은 그림이다.
