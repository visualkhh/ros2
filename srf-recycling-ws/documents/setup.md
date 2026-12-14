# New machine setup — PC · pa200 · pak

Goal: someone starting fresh can follow just this document to get **build · AI servers · simulator tests · robot deployment** working.
Addresses and wireless: [network.md](network.md). Run every command from `srf-recycling-ws/`.

| Machine | Role | Steps |
|---|---|---|
| **PC** (development, Linux or macOS) | Build · simulator · web viz · data-maker · pak cross-build and deploy · AI servers (if needed) | 1 – 7 |
| **pa200** (GPU server) | Detector server `:8768` · VLA server `:8766` · training | 1 · 2 · 4 · 5 · 6 (no build needed) |
| **pak** (robot, Raspberry Pi) | Robot engine only. **No source** — receives the binary the PC cross-builds | 7 (done from the PC) |

Why no source on pak: building on the Pi is slow, and edited code diverges across machines. Code is edited on the PC and moved via git (pa200 does `git pull`); pak only receives what the PC builds.

## 1. Prerequisites (Ubuntu 24.04)

```bash
sudo apt install -y build-essential cmake ninja-build pkg-config git rsync curl \
  qt6-base-dev libgl1-mesa-dev libegl1-mesa-dev libx11-dev libxkbcommon-x11-0 libxcb-cursor0
curl -LsSf https://astral.sh/uv/install.sh | sh      # the venv scripts use uv (required for ml/vla)
```

- CMake 3.25 or newer, a C++20 compiler (`CMakeLists.txt`). With CMake 4, `build.sh` adds `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` automatically.
- The simulator and data-maker need Qt6 Widgets (`build.sh` checks with `pkg-config Qt6Widgets`).
- Robot builds include the D435 camera only when librealsense2 + libjpeg are present (otherwise it builds without the camera).
- A PC that cross-builds for pak needs **Docker** (`tools/cross/build-pi.sh`).
- GPU machines must have a working `nvidia-smi`. The venv scripts use it to pick the CUDA build.
- macOS builds too. Output goes to `build-mac/` instead of `build/` (`paths.sh`).

## 2. Source

```bash
git clone git@github.com:visualkhh/ros2.git && cd ros2
git submodule update --init srf          # srf framework — srf-recycling-ws uses ../srf
cd srf-recycling-ws
```

## 3. Build · test (PC)

```bash
./build.sh            # PC: robot + tools + simulator + viz-web   (on a Pi: robot + tools)
./run-tests.sh        # tests for srf + this workspace
```

| `./build.sh <target>` | Builds |
|---|---|
| `robot` | `srf_recycling_ws_real` (robot engine) |
| `simulator` (PC) | `srf_recycling_ws_simulator` · `_snapshot` · `_dataset` · `_vla_demos` · `_data_maker` |
| `viz-web` (PC) | `srf_recycling_ws_viz_web` (→ `../srf/build/viz/web/`) |
| `data-maker` (PC) | `srf_recycling_ws_data_maker` |
| `data-engine` | Same as `robot` (the data-maker profile uses the same binary with `--profile data-maker`) |
| `tools` | `srf` command (bag · topic) |
| `tests` | Test binaries |

Build folders: Linux `build/` · `../srf/build/`, macOS `build-mac/` · `../srf/build-mac/`. Parallel jobs via `SRF_RECYCLING_WS_JOBS`; `git pull` before building via `SRF_RECYCLING_WS_PULL=1`.

## 4. Python environments (venv) — once per machine

venvs are not in git. Each job gets its own — torch · lerobot versions differ, so they can't share one venv.

| venv | Create | Used by |
|---|---|---|
| `tools/.venv` | `./tools/setting-venv.sh` (`--cpu` · `--cuda`) | Detector server `tools/detect_server.py` `:8768` |
| `ml/vla/.venv` | `./ml/vla/setting-venv.sh` (uv required, lerobot 0.7.0 · torch 2.15.0 cu128) | VLA server `tools/vla_server.py` `:8766` · SmolVLA training `ml/vla/train-smolvla.sh` |
| `ml/.venv` | `./ml/setting-venv.sh` (`--cpu` · `--cuda`) | Detector training `ml/detector/train.py` · simulator data cleanup (`engine-simulator-detector/run.sh`) · `make-vlm-data.sh` |
| `data-maker/labeler/.venv` | `./data-maker/labeler/setting-venv.sh` | bbox labeler (borrows torch from `ml/.venv` — create `ml/.venv` first to save disk) |

### Detector GPU — `tools/.ort-cuda12`

Goal: the detector runs on the GPU. The onnxruntime-gpu currently downloaded looks for CUDA 13, but torch in the same venv uses CUDA 12, so left as is it **silently falls back to the CPU.**
So for CUDA, `tools/setting-venv.sh` installs onnxruntime-gpu **1.26.0 (for CUDA 12)** separately into `tools/.ort-cuda12`.
`use_cuda12_onnxruntime()` in `ml/common/devices.py` uses this folder first if it exists (not in git — install it on each machine).

```bash
# to add just this to an older venv
uv pip install --python tools/.venv/bin/python --target tools/.ort-cuda12 --no-deps onnxruntime-gpu==1.26.0
```

On fallback to the CPU, `artifacts/logs/detect_server.log` shows `[detector] … 실행 실패 → cpu` ("execution failed → cpu").

### (Optional) AI API gateway — `tools/cloude`

Only for PCs that use the `cloude-ai` pick method (viz VLA panel): `cp tools/cloude/.env.example tools/cloude/.env`, fill in the key · model · hourly cap, then `./tools/run-cloude.sh` (`:8769`, stop with `./tools/stop-cloude.sh`).
Without `tools/.venv` it runs on the system `python3`.

## 5. Models · data — not in git, copy from a machine that has them

| What | Location | Read by |
|---|---|---|
| Detector | `artifacts/models/detector/<name>/detector.onnx` (+ `classes.json` …) | `tools/detector.py` — any folder containing `detector.onnx` is a selectable model |
| SmolVLA checkpoint | `artifacts/ml/vla/runs/<run>/checkpoints/<step>/pretrained_model` | `tools/vla_server.py` — model name is `<run>/<step>` |
| Hugging Face cache | `artifacts/ml/hf-cache` | `tools/run-vla.sh` uses it as `HF_HOME` (`HF_HUB_OFFLINE=1`) |
| Model selection | `artifacts/configs/ml/model.json` (in git) | Engine — the robot rewrites it when you pick in viz |
| SAM checkpoints (labeler) | `artifacts/models/sam2/…` · `artifacts/models/sam/…` | [labeler README](../data-maker/labeler/README.md) |

```bash
R=pa200@pa200.local:<path to srf-recycling-ws on pa200>
rsync -a $R/artifacts/models/detector/ artifacts/models/detector/
rsync -a $R/artifacts/ml/hf-cache/ artifacts/ml/hf-cache/
rsync -a $R/artifacts/ml/vla/runs/smolvla-v10/checkpoints/020000/ artifacts/ml/vla/runs/smolvla-v10/checkpoints/020000/   # only the steps you need
```

Current `model.json`: detector `yolo_obb_sim_v3` · VLA `smolvla-v10/020000`. Folders with these names must exist on the server machine.

## 6. Starting the AI servers (pa200, or a PC for testing)

```bash
./run-ai-servers.sh            # detector :8768 (= tools/run-all.sh → tools/run-detect.sh)   stop: ./stop-ai-servers.sh
./run-vla-server.sh            # VLA :8766 (= tools/run-vla.sh; the engine loads the model via /load)   stop: ./stop-vla-server.sh
./status-ai-servers.sh         # detector status (including VLA: ./tools/ai-sidecars.sh status detect vla)
curl -s http://127.0.0.1:8768/health      # models · loaded
curl -s http://127.0.0.1:8766/health      # models (<run>/<step>) · loaded · loading
```

- Servers bind to `0.0.0.0` (`SRF_RECYCLING_WS_AI_BIND`). VLA port: `SRF_RECYCLING_WS_VLA_PORT`. Logs in `artifacts/logs/*.log`, pids in `artifacts/run/*.pid`.
- The detector server has no default model. The caller picks one with `POST /detect/<model>` (the engine uses what `model.json` · viz selected).
- Switch models in viz's Object Detector · VLA panels (the same row is on the recycling tab). The engine node asks the server and records it in `model.json`.

## Testing in the simulator (PC)

```bash
./run-simulator-vizweb-ai.sh                 # detector :8768 + simulator :9000 + web viz :8080 → http://localhost:8080/
./stop-simulator-vizweb-ai.sh
SRF_MISSION_POLICY=vla-local ./run-simulator-vizweb.sh     # with a different policy (detector server run separately)
```

- The simulator's detector URL is `SRF_RECYCLING_WS_DETECT_URL` (default `http://127.0.0.1:8768/detect`).
- Mission policies `artifacts/configs/policy/mission/*.yaml`: `default` (scripted pick) · `vla` (pa200 VLA) · `vla-local` (this PC's VLA `127.0.0.1:8766`). The default comes from `SRF_MISSION_POLICY` (`default` if unset); you can also pick one in viz's recycling tab.
- Simulated detection is late and sometimes misses, like the real robot: `SRF_SIM_DETECT_LATENCY` (0.55 s) · `SRF_SIM_DETECT_DROP` (0.30) · `SRF_SIM_DETECT_FLIP` (0.08).

## 7. Deploying to pak (robot) — from the PC

```bash
./tools/cross/build-pi.sh      # arm64 build in Docker (first run fetches pak's librealsense2 into ~/.cache/srf-cross/pi)
./tools/cross/deploy-pi.sh     # to pak:~/srf-robot/srf-recycling-ws/ — a running engine must be restarted to pick it up
# or all at once: build committed code (origin/main) → deploy → restart engine → check it came up
./tools/cross/ship-pak.sh [ref]
```

- `PI_HOST` (default `pak`, ssh name) · `PI_ROOT` (default `/home/pak/srf-robot`). Passwordless ssh into `pak` is required.
- Deployed: `build/srf_recycling_ws_real` (stripped) · `bin/srf` · `engine/description/` · `artifacts/maps/` (existing files not overwritten) · `artifacts/configs/` (newer files edited on pak not overwritten) · `run.sh`.
- Start the engine on pak: `cd ~/srf-robot/srf-recycling-ws && ./run.sh` (`ship-pak.sh` starts it with logs in `artifacts/logs/engine.log`).
- `run.sh` calls the detector at `http://pa200.local:8768/detect` (change with `SRF_RECYCLING_WS_DETECT_URL`) → `pa200.local` must resolve on pak ([network.md](network.md)).
- Web viz runs on the PC with `./run-viz-web.sh` (connects to pak.local:9000). `ship-pak.sh` tells you at the end if viz changed.

## 8. SmolVLA training (pa200)

```bash
VERSION=v11 STEPS=20000 BATCH=16 nohup ./ml/vla/train-smolvla.sh > artifacts/logs/train-smolvla.log 2>&1 &   # keeps running if ssh drops
# default VERSION=v11 (pick-only format). For the old v10 format add FORMAT=v10. Demo data: artifacts/datasets/vla/<VERSION>
```

Checkpoints accumulate every 2000 steps in `artifacts/ml/vla/runs/smolvla-<version>/checkpoints/<step>` and show up immediately in the VLA server's `/health` `models`.
Demo data and details: [ml/vla/README.md](../ml/vla/README.md).
