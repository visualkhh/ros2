#!/usr/bin/env python3
"""작은 CenterNet 식 물체 검출기 (순수 PyTorch). VLM(SmolVLM2-256M)이 글자로 내는 bbox 는 IoU 가 2~6 % 라 못 쓰므로,
"보이는 물체 전부" 질문(detect)에는 이 검출기가 답한다 (tools/vlm_server.py). 학습 데이터는 VLM 과 같은 데이터셋(labels.jsonl).

  ml/.venv/bin/python ml/detector/train.py --data artifacts/datasets/vlm/v10 --out artifacts/ml/detector/runs/v10 [--epochs 40]

입력: 이미지를 384x288 로 줄인다 (카메라마다 비율이 달라도 bbox 는 0~1 정규화라 상관없다).
출력(stride 4, 96x72): 히트맵 7 · 크기(w,h 0~1) 2 · 중심 오프셋 2.  클래스 = 물체 variant 7 가지.
"""
import argparse
import json
import math
import random
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from PIL import Image

CLASSES = [
    "can/coca_cola_250ml", "can/crushed_coca_cola_250ml", "pet/monster_ball_soda_220ml", "pet/monster_ball_soda_220ml_bare",
    "paper/choco_emong_190ml", "paper/matcha_emong_190ml", "obstacle/cardboard_box",
    # 회수통(바구니)과 그 안쪽 뒷벽의 AprilTag: 지도 마커 bin_<종류>·tag_<번호> 의 3D 상자를 투영한 bbox 가 정답이다
    "bin/can", "bin/pet", "bin/paper", "tag/30", "tag/31", "tag/32",
    # 손목 D435 아래에 늘 보이는 그립퍼 (실사진 labeler 라벨로만 배운다, 시뮬 데이터에는 없다). 기존 인덱스를 지키려고 맨 뒤에 둔다
    "obstacle/gripper",
    # 찌그러진 종이팩 (실사진 labeler 라벨로만 배운다). 기존 인덱스를 지키려고 맨 뒤에 둔다
    "paper/crushed_choco_emong_190ml", "paper/crushed_matcha_emong_190ml",
    # 찌그러진 몬스터볼 페트 (시뮬레이터도 만든다). 기존 인덱스를 지키려고 맨 뒤에 둔다
    "pet/crushed_monster_ball_soda_220ml",
]
MARKER_CLASS = {"bin": "bin/", "tag": "tag/"}  # 마커 이름 접두사 → 클래스 접두사 (bin_can → bin/can, tag_30 → tag/30)
MIN_PIXELS = 6  # 마커 상자가 이보다 작으면 정답에서 뺀다 (태그는 멀면 아주 작다)
W, H = 384, 288
STRIDE = 4
MIN_RATIO = 0.3  # vqa.py 와 같은 기준: 이보다 많이 가려진 물체는 정답에서 뺀다


def conv(i, o, s=1):
    return nn.Sequential(nn.Conv2d(i, o, 3, s, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True))


class Block(nn.Module):
    def __init__(self, c):
        super().__init__()
        self.a, self.b = conv(c, c), nn.Sequential(nn.Conv2d(c, c, 3, 1, 1, bias=False), nn.BatchNorm2d(c))

    def forward(self, x):
        return F.relu(x + self.b(self.a(x)))


class Net(nn.Module):
    def __init__(self, classes=len(CLASSES)):
        super().__init__()
        self.stem = conv(3, 32, 2)                                           # /2
        self.e1 = nn.Sequential(conv(32, 48, 2), Block(48))                  # /4
        self.e2 = nn.Sequential(conv(48, 96, 2), Block(96), Block(96))       # /8
        self.e3 = nn.Sequential(conv(96, 160, 2), Block(160), Block(160))    # /16
        self.e4 = nn.Sequential(conv(160, 224, 2), Block(224))               # /32
        self.l4, self.l3, self.l2 = nn.Conv2d(224, 128, 1), nn.Conv2d(160, 128, 1), nn.Conv2d(96, 128, 1)
        self.l1 = nn.Conv2d(48, 128, 1)
        self.smooth = nn.Sequential(conv(128, 128), conv(128, 128))
        self.heat = nn.Sequential(conv(128, 64), nn.Conv2d(64, classes, 1))
        self.size = nn.Sequential(conv(128, 64), nn.Conv2d(64, 2, 1))
        self.offset = nn.Sequential(conv(128, 64), nn.Conv2d(64, 2, 1))
        # 화면 속 긴 축 방향 (누운 물품): cos 2θ, sin 2θ (축은 앞뒤가 같아 2θ). θ = 화면 x 축에서 잰 각
        self.angle = nn.Sequential(conv(128, 64), nn.Conv2d(64, 2, 1))
        self.heat[-1].bias.data.fill_(-2.19)  # 처음엔 모두 "없음" (focal loss 관례)

    def forward(self, x):
        x = self.stem(x)
        c1 = self.e1(x)
        c2 = self.e2(c1)
        c3 = self.e3(c2)
        c4 = self.e4(c3)
        p = self.l4(c4)
        p = F.interpolate(p, size=c3.shape[-2:], mode="nearest") + self.l3(c3)
        p = F.interpolate(p, size=c2.shape[-2:], mode="nearest") + self.l2(c2)
        p = F.interpolate(p, size=c1.shape[-2:], mode="nearest") + self.l1(c1)
        p = self.smooth(p)
        return torch.sigmoid(self.heat(p)), torch.sigmoid(self.size(p)), torch.sigmoid(self.offset(p)), torch.tanh(self.angle(p))


def image_axis(lab, o):
    """누운 물품의 화면 속 긴 축 방향 θ (화면 x 축에서 아래로 +, rad, 학습 입력 W x H 기준). 서 있으면 None (위에서 보면 방향이 없다).
    실제 사진 라벨(labeler): axis_deg (원본 화면 기준) 를 그대로. 시뮬레이터 라벨: 세계 긴 축(yaw) 을 카메라로 투영한다"""
    if not o.get("lying") and not str(o.get("variant", "")).startswith("obstacle/"):
        return None
    if o.get("axis_deg") is not None:
        a = math.radians(o["axis_deg"])
        return math.atan2(math.sin(a) * H / lab["height"], math.cos(a) * W / lab["width"])
    if "camera" not in lab or "world" not in o:
        return None
    cam = lab["camera"]
    t, r = cam["world_from_optical"]["t"], cam["world_from_optical"]["r"]  # r: 3x3 행 우선 (world_from_optical)
    x, y, z = o["world"]
    z += 0.025  # 누운 물품 축 높이 (반지름쯤)
    pts = []
    for s in (-0.04, 0.04):
        p = (x + s * math.cos(o["yaw"]) - t[0], y + s * math.sin(o["yaw"]) - t[1], z - t[2])
        q = [r[0] * p[0] + r[3] * p[1] + r[6] * p[2], r[1] * p[0] + r[4] * p[1] + r[7] * p[2], r[2] * p[0] + r[5] * p[1] + r[8] * p[2]]  # Rᵀ p
        if q[2] <= 0.02:
            return None
        pts.append((cam["fx"] * q[0] / q[2] + cam["cx"], cam["fy"] * q[1] / q[2] + cam["cy"]))
    du, dv = pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]
    if math.hypot(du, dv) < 3.0:  # 축이 카메라를 향해 거의 점으로 보인다
        return None
    # 학습 입력은 W x H 로 줄인다: 가로·세로 축척이 다르면 각도도 바뀐다
    return math.atan2(dv * H / lab["height"], du * W / lab["width"])


def load_rows(dirs):
    rows = []
    for d in dirs:
        d = Path(d)
        for line in (d / "labels.jsonl").open():
            lab = json.loads(line)
            w, h = lab["width"], lab["height"]
            boxes = []
            for o in lab["objects"]:
                if o["visible"] and o["bbox"] and o["visible_ratio"] >= MIN_RATIO and o["variant"] in CLASSES:
                    x0, y0, x1, y1 = o["bbox"]
                    boxes.append((CLASSES.index(o["variant"]), x0 / w, y0 / h, x1 / w, y1 / h, image_axis(lab, o)))
            for m in lab.get("markers", []):  # 회수통·태그: 화면에 보이고 가려지지 않은 것만
                prefix, _, rest = m["name"].partition("_")
                name = MARKER_CLASS.get(prefix, "") + rest
                if prefix in MARKER_CLASS and name in CLASSES and m.get("in_view") and m.get("bbox") and m["visible_ratio"] >= MIN_RATIO:
                    x0, y0, x1, y1 = m["bbox"]
                    if x1 - x0 >= MIN_PIXELS and y1 - y0 >= MIN_PIXELS:
                        boxes.append((CLASSES.index(name), x0 / w, y0 / h, x1 / w, y1 / h, None))
            rows.append((str(d / lab["image"]), boxes))
    return rows


class Data(torch.utils.data.Dataset):
    def __init__(self, rows, train):
        self.rows, self.train = rows, train

    def __len__(self):
        return len(self.rows)

    def __getitem__(self, i):
        path, boxes = self.rows[i]
        image = Image.open(path).convert("RGB").resize((W, H), Image.BILINEAR)
        x = torch.from_numpy(np.asarray(image).copy()).permute(2, 0, 1).float() / 255.0
        boxes = list(boxes)
        has_tag = any(CLASSES[c].startswith("tag/") for c, *_ in boxes)  # 뒤집으면 태그 무늬가 거울상이 되어 번호를 못 가린다
        if self.train and not has_tag and random.random() < 0.5:  # 좌우 뒤집기
            x = x.flip(-1)
            boxes = [(c, 1 - x1, y0, 1 - x0, y1, None if a is None else math.pi - a) for c, x0, y0, x1, y1, a in boxes]
        heat = torch.zeros(len(CLASSES), H // STRIDE, W // STRIDE)
        size = torch.zeros(2, H // STRIDE, W // STRIDE)
        offset = torch.zeros(2, H // STRIDE, W // STRIDE)
        mask = torch.zeros(1, H // STRIDE, W // STRIDE)
        angle = torch.zeros(2, H // STRIDE, W // STRIDE)
        angle_mask = torch.zeros(1, H // STRIDE, W // STRIDE)
        gh, gw = H // STRIDE, W // STRIDE
        ys, xs = torch.meshgrid(torch.arange(gh), torch.arange(gw), indexing="ij")
        for c, x0, y0, x1, y1, a in boxes:
            cx, cy = (x0 + x1) / 2 * gw, (y0 + y1) / 2 * gh
            ix, iy = min(int(cx), gw - 1), min(int(cy), gh - 1)
            sx, sy = max(0.8, (x1 - x0) * gw / 6), max(0.8, (y1 - y0) * gh / 6)
            g = torch.exp(-((xs - ix) ** 2 / (2 * sx ** 2) + (ys - iy) ** 2 / (2 * sy ** 2)))
            heat[c] = torch.maximum(heat[c], g)
            heat[c, iy, ix] = 1.0
            size[:, iy, ix] = torch.tensor([x1 - x0, y1 - y0])
            offset[:, iy, ix] = torch.tensor([cx - ix, cy - iy])
            mask[0, iy, ix] = 1.0
            if a is not None:
                angle[:, iy, ix] = torch.tensor([math.cos(2 * a), math.sin(2 * a)])
                angle_mask[0, iy, ix] = 1.0
        return x, heat, size, offset, mask, angle, angle_mask


def focal(pred, gt):
    pos = gt.eq(1).float()
    neg = 1 - pos
    pred = pred.clamp(1e-4, 1 - 1e-4)
    pos_loss = torch.log(pred) * (1 - pred) ** 2 * pos
    neg_loss = torch.log(1 - pred) * pred ** 2 * (1 - gt) ** 4 * neg
    n = pos.sum().clamp(min=1)
    return -(pos_loss.sum() + neg_loss.sum()) / n


def decode(heat, size, offset, threshold=0.4, top=20):
    """한 장의 출력 → [(class, score, x0, y0, x1, y1)] (0~1)"""
    gh, gw = heat.shape[-2:]
    peak = (F.max_pool2d(heat[None], 3, 1, 1)[0] == heat).float() * heat
    scores, index = peak.flatten().topk(min(top, peak.numel()))
    out = []
    for s, k in zip(scores.tolist(), index.tolist()):
        if s < threshold:
            break
        c, rem = divmod(k, gh * gw)
        iy, ix = divmod(rem, gw)
        w, h = size[0, iy, ix].item(), size[1, iy, ix].item()
        cx, cy = (ix + offset[0, iy, ix].item()) / gw, (iy + offset[1, iy, ix].item()) / gh
        out.append((c, s, max(0.0, cx - w / 2), max(0.0, cy - h / 2), min(1.0, cx + w / 2), min(1.0, cy + h / 2)))
    return out


def iou(a, b):
    x0, y0, x1, y1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


@torch.no_grad()
def evaluate(net, rows, device, threshold=0.4):
    """정밀도·재현율 (IoU≥0.5, 종류까지) 과 누운 물품의 화면 긴 축 각도 오차 (맞춘 상자의 중앙값, 도)"""
    net.eval()
    tp = fp = fn = 0
    angle_errors = []
    for path, boxes in rows:
        image = Image.open(path).convert("RGB").resize((W, H), Image.BILINEAR)
        x = torch.from_numpy(np.asarray(image).copy()).permute(2, 0, 1).float().div(255)[None].to(device)
        heat, size, offset, angle = (t[0].cpu() for t in net(x))
        preds = decode(heat, size, offset, threshold)
        gh, gw = heat.shape[-2:]
        used = set()
        for c, s, *box in preds:
            best, best_j = 0.0, -1
            for j, (gc, *gbox) in enumerate(boxes):
                if j in used or gc != c:
                    continue
                v = iou(box, gbox[:4])
                if v > best:
                    best, best_j = v, j
            if best >= 0.5:
                tp += 1
                used.add(best_j)
                truth = boxes[best_j][5]
                if truth is not None:
                    ix = min(gw - 1, int((box[0] + box[2]) / 2 * gw)); iy = min(gh - 1, int((box[1] + box[3]) / 2 * gh))
                    guess = math.atan2(angle[1, iy, ix].item(), angle[0, iy, ix].item()) / 2
                    d = (guess - truth) % math.pi
                    angle_errors.append(math.degrees(min(d, math.pi - d)))
            else:
                fp += 1
        fn += len(boxes) - len(used)
    precision = tp / max(1, tp + fp)
    recall = tp / max(1, tp + fn)
    angle_error = float(np.median(angle_errors)) if angle_errors else float("nan")
    return precision, recall, angle_error


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", nargs="+", required=True, help="데이터셋 폴더(train/val/test 를 가진) 또는 labels.jsonl 폴더들")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--batch", type=int, default=32)
    parser.add_argument("--lr", type=float, default=2e-3)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--device", default="auto")
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--init", type=Path, help="이 detector.pt 에서 이어 학습한다 (새 카메라·데이터를 더할 때 빨리)")
    args = parser.parse_args()
    device = "cuda" if args.device == "auto" and torch.cuda.is_available() else ("cpu" if args.device == "auto" else args.device)
    root = [Path(d) for d in args.data]
    train_rows = load_rows([r / "train" for r in root])
    val_rows = load_rows([r / "val" for r in root])
    test_rows = load_rows([r / "test" for r in root])
    if args.limit:
        train_rows, val_rows, test_rows = train_rows[: args.limit], val_rows[: args.limit // 4], test_rows[: args.limit // 4]
    print(f"[detector] train {len(train_rows)} · val {len(val_rows)} · test {len(test_rows)} · device {device}", flush=True)
    net = Net()
    if args.init:
        net.load_state_dict(torch.load(args.init, map_location="cpu"))
        print(f"[detector] {args.init} 에서 이어 학습", flush=True)
    net = net.to(device)
    print(f"[detector] 파라미터 {sum(p.numel() for p in net.parameters()) / 1e6:.2f} M", flush=True)
    loader = torch.utils.data.DataLoader(Data(train_rows, True), batch_size=args.batch, shuffle=True, num_workers=args.workers,
                                         drop_last=True, persistent_workers=args.workers > 0)
    optimizer = torch.optim.AdamW(net.parameters(), lr=args.lr, weight_decay=1e-4)
    total = args.epochs * len(loader)
    scheduler = torch.optim.lr_scheduler.OneCycleLR(optimizer, max_lr=args.lr, total_steps=total, pct_start=0.1)
    args.out.mkdir(parents=True, exist_ok=True)
    started = time.time()
    for epoch in range(args.epochs):
        net.train()
        loss_sum = 0.0
        for x, heat, size, offset, mask, angle, angle_mask in loader:
            x, heat, size, offset, mask, angle, angle_mask = (t.to(device) for t in (x, heat, size, offset, mask, angle, angle_mask))
            with torch.autocast(device_type="cuda", dtype=torch.bfloat16, enabled=device == "cuda"):
                ph, ps, po, pa = net(x)
            ph, ps, po, pa = ph.float(), ps.float(), po.float(), pa.float()
            n = mask.sum().clamp(min=1)
            na = angle_mask.sum().clamp(min=1)
            loss = (focal(ph, heat) + 5.0 * ((ps - size).abs() * mask).sum() / n + 1.0 * ((po - offset).abs() * mask).sum() / n
                    + 1.0 * ((pa - angle).abs() * angle_mask).sum() / na)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            scheduler.step()
            loss_sum += loss.item()
        msg = f"[detector] epoch {epoch + 1}/{args.epochs} loss {loss_sum / len(loader):.4f} ({time.time() - started:.0f}s)"
        if (epoch + 1) % 5 == 0 or epoch + 1 == args.epochs:
            p, r, a = evaluate(net, val_rows[:300], device)
            msg += f" · val 정밀도 {p * 100:.1f}% 재현율 {r * 100:.1f}% (IoU≥0.5) · 긴 축 각도 오차 {a:.1f}°"
            torch.save(net.state_dict(), args.out / "detector.pt")
        print(msg, flush=True)
    precision, recall, angle_error = evaluate(net, test_rows, device)
    print(f"[detector] test 정밀도 {precision * 100:.1f}% 재현율 {recall * 100:.1f}% (IoU≥0.5, 종류까지 같아야 맞다) · 긴 축 각도 오차 {angle_error:.1f}°", flush=True)
    (args.out / "test.txt").write_text(f"precision={precision:.4f}\nrecall={recall:.4f}\nangle_error_deg={angle_error:.2f}\nclasses={json.dumps(CLASSES)}\n")
    # ONNX: 입력 1x3x288x384 (0~1 RGB) → heat · size · offset
    net.eval().cpu()
    torch.onnx.export(net, torch.zeros(1, 3, H, W), args.out / "detector.onnx", input_names=["image"], output_names=["heat", "size", "offset", "angle"],
                      opset_version=17, dynamic_axes=None)
    (args.out / "classes.json").write_text(json.dumps({"classes": CLASSES, "width": W, "height": H, "stride": STRIDE}))
    print(f"[detector] → {args.out}/detector.onnx", flush=True)


if __name__ == "__main__":
    main()
