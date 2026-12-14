# Concepts — where the robot uses AI

## 0. In one sentence

**Mission code (rules) does the work step by step; AI handles only the "eyes" (detector) and the selectable "hands" (VLA · AI API pick).**
The arena is a closed 2.4×2.0 m maze with 3 recycling bins (can · PET · paper). The robot finds items, picks them up and drops them in the matching bin.

```
Wrist RealSense image ──▶ object_detector ──POST /detect/<model>──▶ detect_server :8768 (YOLO-OBB)
                          │  object boxes + AprilTags → 3D via depth → tracks · map markers
                          ▼
                    mission_manager (rules: search → lock on → pick → drop)
                          │ pick method (policy artifacts/configs/policy/mission/*.yaml)
                          ├─ script (default) : IK to the position measured during lock on
                          ├─ vla              : vla_pilot ──POST /act/<run>/<step>──▶ vla_server :8766 (SmolVLA, 10 Hz)
                          └─ claude           : ──POST /<provider>/vla──▶ cloude_ai_server :8769 (Claude · OpenCode, once)
                          (if vla · claude fail to grasp, fall back to script)
```

## 1. Why it is split this way

- **Position must be numerically accurate.** Boxes that large language/vision models emit as text are off by a few cm to tens of cm. So "where is it" is answered by a small, fast **dedicated detector** that outputs boxes, and the 3D position is measured from the **depth** inside the box.
- **Rules are more reliable for sequencing.** The search → pick → drop order and safety (speed · joint limits · timeouts) are owned by the engine's mission code. Model output is always a "candidate" and only moves the robot after passing checks.
- **Picking is swappable.** At the same point, policy selects one of script · VLA · AI API, and failures fall back to script → trying a new method never stalls the mission.
- **Heavy models run on the PC.** The robot (Pi) only sends images; a PC server with a GPU answers. Model files are not on the robot.

## 2. One line per model

| | Input | Output | Training | Docs |
|---|---|---|---|---|
| Detector (YOLO-OBB default) | One image | `[{category, label, bbox 0~1000, angle, angle_confidence}]` + `tags` | Continued training on simulator and real-photo labels | [yolo-obb/README.md](yolo-obb/README.md) |
| VLA (SmolVLA) | Instruction + wrist color · depth + 9 state values | 50 steps of `[v, w, j1~4, grip, done]` | Imitation learning from simulator teacher demos | [vla/VLA.md](vla/VLA.md) |
| AI API (Claude · OpenCode) | Wrist image + state JSON | Grasp plan JSON (bbox · pose · joint order) | None (prompting) | [tools/cloude/README.md](../tools/cloude/README.md) |
| VLM · LLM | Image + question / chat | Text | LoRA for VLM only | [vlm/VLM.md](vlm/VLM.md) · [llm/README.md](llm/README.md) — not called by the engine today |

## 3. Terms

| Term | Meaning |
|---|---|
| Detect | Finding the class and box of objects in an image. Box coordinates are integers `[x0, y0, x1, y1]` with the image size scaled to 0~1000 |
| OBB | Oriented bounding box. Gives the long-axis angle of an item lying down |
| AprilTag | Black-and-white marker on the inner back wall of a bin (tag36h11, 30 = can · 31 = pet · 32 = paper). The detection server reads it too, to confirm the bin type |
| lock on | The mission step that picks one object to grab and stops in front of it |
| VLA | Vision-Language-Action. Image + instruction + robot state → joint commands directly |
| Teacher | A script that picks using simulator ground truth. It produces the VLA's target actions → [vla/teacher.md](vla/teacher.md) |
| Episode (demo) | A record of one pick by the teacher (10 Hz observations + actions) |
| Checkpoint `<run>/<step>` | A model saved during VLA training (e.g. `smolvla-v11/020000`) |

## 4. VLA is not reinforcement learning

It is **imitation learning (behavior cloning)**. There is no reward and no loop where the policy learns by trial. It regresses to copy the (observation, action) pairs the teacher produced.
"How to recover when things drift" is added with DART: while recording demos, noise is occasionally injected into the executed actions, while the target stays the teacher's clean action.
Because it learns from simulator data only, a gap to the real robot remains (images · physics · arm zero). The arm zero is compensated without retraining via `artifacts/configs/offset/real_vla_gripper_offset.json`.

## 5. The simulator produces the training data

The simulator is not a training method but a **data factory**: it outputs images together with the answers (ground truth).

| Factory | What | Used by |
|---|---|---|
| `simulator/tools/dataset.cpp` · data-maker | Images of randomized scenes + object boxes · outlines · visible ratio · bins · tags | Detectors (`ml/detector` · `ml/yolo-*`), VLM |
| `simulator/tools/vla_demos.cpp` | Teacher pick demos (wrist color · depth · joints · current · actions) | VLA |

`ml/` does not link simulator code; it reads only the output files. Real photos are labeled with the data-maker labeler and mixed into the detection data (the gripper and crushed-carton classes are learned only from real-photo labels — see the `CLASSES` comment in `ml/detector/train.py`).

## 6. Logging

- Each server logs requests and responses to `artifacts/logs/<server>_server.log` (images as size only). The AI API writes one line per call to `artifacts/logs/cloude_usage.jsonl`.
- Engine side: `object_detector/status` (detection round-trip time · last response), `vla_pilot/status` (request count · mean ms · server `/health`) — viewable in the viz panels.
