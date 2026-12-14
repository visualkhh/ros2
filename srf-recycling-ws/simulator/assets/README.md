# Simulator texture photos

## Goal

Make items, floor, walls and boxes seen by the simulator camera (wrist RealSense) look like the real photos.
That way, training data built from simulator images (detector · VLM · VLA) also works on real camera images.
So every visible surface is textured with an image cropped from a photo we took ourselves.

## How they are loaded

- When code looks up a texture as `photo/<folder>/<name>`, it reads `simulator/assets/photos/<folder>/<name>.png`
  (`make` in `simulator/render/textures.cpp`; CMake passes the folder location as `SRF_RECYCLING_WS_PHOTO_DIR` — `CMakeLists.txt`).
- If the file is missing, a pink 8×8 image is used. The simulator still runs, but the surface shows pink so it is noticed right away.
- The photos are committed to the repo.

## Folders and where they are used

| Folder | Textures (`.png`) | Used for | Source |
|---|---|---|---|
| `coca-cola-250ml` | `can_wrap` (full wrap around the body) | Can body — `can()` in `simulator/world/items.cpp` | `orig_front.jpg` `orig_back.jpg` |
| `pokemon-monsterball-soda-220ml` | `pet_wrap` (labeled bottle), `pet_bare_wrap` (label removed) | Pentagonal PET bottle body — `bottle()` in `items.cpp` | `orig_front.jpg` `orig_back.jpg` `orig_bare.jpg` |
| `namyang-chocoemong-190ml` | `front` `back` `right` `left` | Four sides of the Choco Emong milk carton — `milk_carton()` in `items.cpp` | `orig_front.jpg` `orig_side.jpg` |
| `namyang-malchaemong-190ml` | `front` `back` `right` `left` | Four sides of the Matcha Emong milk carton — same place | `orig_front.jpg` `orig_side.jpg` |
| `carpet-floor` | `floor` | Carpet floor (repeats every 0.6 m, darkened to match the real one) — `simulator/world/facility.cpp` | `orig.jpg` |
| `acrylic-wall` | `wall` | Maze wall panels — `facility.cpp` | `orig.jpg` (`orig_with_floor.jpg` is reference only) |
| `cardboard-obstacle` | `big` (wide face) `side` (narrow face) `plain` (top and bottom) | Cardboard box obstacles — `add_obstacle_instances()` in `simulator/world/recycling_world.cpp` | `orig_big.jpg` `orig_side.jpg` |
| `apriltag-36h11` | `tag30` `tag31` `tag32` | AprilTags on the inner back wall of the bins (5.7 cm per side) — `facility.cpp` | None (tag36h11 images used as-is) |
| `bin` | None | Unused. Bins are plain white boxes in code (`BinSpec` in `recycling_world.hpp`) | `orig.jpg` `orig_tag.jpg` (real-object reference) |

AprilTag IDs: 30 = can, 31 = PET, 32 = paper bin (`RecyclingLayout::tags` in `simulator/world/recycling_world.hpp`).

## Building the textures

```
tools/.venv/bin/python simulator/assets/make_textures.py
```

`simulator/assets/make_textures.py` crops the source photos (`orig*.jpg`) into the `.png` files in the table above.

- Crop regions are written as fractions of the photo size `(x0, y0, x1, y1)`. When photos are retaken, only those fractions change.
- Cans · PET bottles: a front photo of a round (pentagonal) body looks compressed at the edges. So the horizontal axis is unrolled by angle (asin) and the front and back photos are joined into one full wrap.
- PET bottles: the bottle body must be transparent so the label and drink behind show through. So bright, colorless areas (where the white paper behind shows through) get partial alpha, and the colored, printed label stays opaque (`clear_alpha`).
- Milk cartons: there is no back photo, so `back` reuses the front photo and `left` reuses the right-side photo.
- This script does not generate the AprilTag images.

## Adding a new item or surface

1. Put photos in `photos/<new folder>/orig*.jpg`.
2. Add a crop line to `make_textures.py` to produce the `.png`.
3. Reference it in code with `textured("photo/<new folder>/<name>")` (or `tex(...)` in `facility.cpp`).
