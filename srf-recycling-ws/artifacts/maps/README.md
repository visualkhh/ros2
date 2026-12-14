# Maps (`artifacts/maps/`)

## Goal

Keep the **occupancy grid map** the robot uses to localize and plan paths together with the **named spots (markers) and zones** the mission drives to,
one folder per map. Because the map and markers share the same frame (`map`), a mission like "go to the front of the can bin"
still goes to the right spot when you just swap in a different map.

## Folder layout

```
artifacts/maps/
├── map.json              last map used (name · last pose)
├── recycling_facility/   default map (Project 3 recycling maze)
│   ├── map.yaml          ROS map_server format (image, resolution, origin, thresholds)
│   ├── map.pgm           P5 8-bit image (wall 0, free 254, unknown 205)
│   └── markers.yaml      markers and zones (if missing, only the map loads and a warning is logged)
└── <other map>/          same layout
```

`map.yaml` · `map.pgm` use the same format as ROS map_server/map_saver, so they can be exchanged with ROS.

## Map chosen when the simulator starts

`simulator/main.cpp` passes it to the engine's (`engine/engine.cpp`) `map_catalog` node.

| How | Map chosen | Pose |
|---|---|---|
| (no option) | Last map in `map.json`; `recycling_facility` if that folder is missing | The map's `role: start` marker, plus the simulator sends the true start pose (0.55, 0.55, 0°) as `initialpose` after 3 seconds |
| `--map NAME` | `artifacts/maps/NAME/` | Same as above |
| `--no-map` | None loaded | None |
| `--slam` | None loaded; a new map is built (cartographer `mapping` mode) | The simulator does not send `initialpose` |

The simulator carries over only the map name from `map.json`, not the pose (`restore = map`),
because the robot is placed back at the start on every launch. The real robot stays where it was when shut down, so it carries over the pose too (`map_and_pose`).

`map.json` format (rewritten by `map_catalog` when a map is loaded or saved, and when the robot moves more than 5 cm or 3°):

```json
{"map":"recycling_facility","pose":{"x":0.52,"y":0.75,"yaw":-0.57,"frame":"map"},"pose_source":"tracked","updated":"2026-12-07 07:20:09"}
```

## Load · save (services)

The `map_catalog` node (`engine/core/nodes/map/map_catalog.cpp` in the srf repo) manages this folder. The web viz map editor (`viz/web/www/plugins/mapeditor.js` in the srf repo) and mission panel (`viz/web/www/plugins/mission.js`) call these services.

| Service | What it does |
|---|---|
| `map_catalog/load_map` | Opens the folder's `map.yaml`, switches pose estimation to `localization`, loads `markers.yaml` into `map_marker`, and announces the `role: start` marker as `initialpose` |
| `map_catalog/save_map` | Saves the current map to `map.yaml` · `map.pgm` and the current markers and zones to `markers.yaml`. An empty name becomes `map_YYYYMMDD_HHMMSS` |
| `map_catalog/delete_map` · `unload_map` | Delete · unload |
| `map_catalog/get_map_image` · `put_map_image` | Exchange the map image (map editing) |
| `map_catalog/set_slam_mode` | Change SLAM mode |

Topics: `map_list` (folder list) · `map_name` (current map) · `map_status` (status text).

## Default map `recycling_facility`

Map of the simulator maze (2.4 × 2.0 m, `RecyclingLayout` in `simulator/world/recycling_world.hpp`).

- Resolution 0.05 m, 68 × 60 cells, origin (−0.5, −0.5) → covers up to 0.5 m around the maze.
- Same rules as the simulator's ground-truth map (`RecyclingWorld::truth_map()`, `simulator/world/recycling_world.cpp`):
  - Only **static things** — walls, posts, bin walls — are painted as walls. A cell is painted if anything overlaps it at all, so wall panels (1.2 cm) thinner than a cell (5 cm) are not lost.
  - Anything 5 cm tall or lower (the 2.5 cm lip at the bin opening) is not painted, since the lidar (at 12.2 cm height) cannot see it either.
  - Cardboard box obstacles and items are left out, since their positions change with every scene.
  - Inside the maze is free; outside is unknown.

### Markers (`markers:`)

| Name | kind | Position (m) | Meaning · used by |
|---|---|---|---|
| `robot_home` | `home` | (0.55, 0.55), 0° | Start position (`role: start`). Used as `initialpose` when the map opens, and the target of the "처음 위치로" (return to start) command (`engine/nodes/mission/mission_manager.cpp`) |
| `search_1` ~ `search_13` | `search` | Throughout the maze | Spots visited when searching for items, in numeric order (`search_route` in `mission_manager.cpp`) |
| `bin_30_approach` | `approach` | (1.85, 0.5), 0° | Where to stand in front of the can bin (`role: bin_approach`, `tag: 30`, `category: can`) |
| `bin_31_approach` | `approach` | (1.85, 1.0), 0° | In front of the PET bin (`tag: 31`, `category: pet`) |
| `bin_32_approach` | `approach` | (1.85, 1.5), 0° | In front of the paper bin (`tag: 32`, `category: paper`) |

The mission finds `approach` markers by `role: bin_approach` and `category` when it goes to drop an item (`deliver` in `mission_manager.cpp`).

### Zones (`zones:`)

| Name | kind | Shape | Meaning · used by |
|---|---|---|---|
| `cell_1` ~ `cell_9` | `cell` | Box (splits the maze into 3 × 3 cells) | Path planning works cell by cell (`engine/nodes/nav/nav_cell_planner.cpp`). The detector treats objects that fall in no cell (including a 25 cm margin) as behind a wall and drops them (`engine/nodes/detect/object_detector.cpp`) |
| `gate_1` ~ `gate_10` | `gate` | Line (two points) | Passage between neighboring cells; the line crossed when moving from one cell to the next (`nav_cell_planner.cpp`) |
| `bin_30` · `bin_31` · `bin_32` | `bin` | Box 0.19 × 0.24 × 0.25 m, center (2.2, y, 0.125) | Bin positions (`tag`, `category`). The mission uses them for drop position and height (`deliver`); the detector uses them to recognize bins |

## `markers.yaml` format

```yaml
markers:
  - name: bin_30_approach
    kind: approach
    frame_id: map
    position: [1.85, 0.5, 0]
    orientation: [0, 0, 0, 1]          # quaternion x, y, z, w
    properties: {role: bin_approach, tag: 30, category: can}
zones:
  - name: cell_1
    kind: cell
    frame_id: map
    shape: box                          # box: defined by position · orientation · size
    position: [0.41, 0.3333, 0]
    orientation: [0, 0, 0, 1]
    size: [0.82, 0.6667, 0]
  - name: gate_1
    kind: gate
    frame_id: map
    shape: path                         # path: polygon points (a gate has two)
    polygon: [[0.444, 1.558], [0.447, 1.142]]
```

Units are m and rad. `properties` are string keys and values.

## Regenerating the ground-truth map

```
./build.sh simulator
$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_snapshot --export-map DIR   # build folder: mac build-mac/, Linux build/ (paths.sh)
```

`simulator/tools/snapshot.cpp` writes `truth_map()` to `DIR/map.yaml` · `DIR/map.pgm` and writes an **empty** `DIR/markers.yaml`.
Exporting straight into `recycling_facility` would wipe its markers and zones, so export to another folder and copy only the image.

## Other map folders

| Folder | Size | Notes |
|---|---|---|
| `map_20261120_*` · `map_20261123_*` | 91×128 ~ 365×319 cells (0.05 m) | No markers |
| `map_20261129_190536` · `map_20261129_231544` | 500×300 cells (25 × 15 m), origin (−0.5, −0.5) | Have markers, but with spot names that don't exist in the current maze |

These folders don't match the current maze (2.4 × 2.0 m) in size, so they are not used by default. They open only when chosen with `--map`.
