#!/usr/bin/env python3
"""SmolVLM2 LoRA 미세조정 (CPU). vqa.py 가 만든 jsonl 로 학습한다.

  ml/.venv/bin/python ml/vlm/train.py --data vqa.jsonl --out artifacts/ml/vlm/runs/v1

- 비전 인코더·커넥터는 고정, 언어 모델 attention(q/k/v/o)에만 LoRA. 답 토큰에만 손실.
- 에폭마다 <out>/adapter 저장 (+ adapter/epoch.txt). 멈췄다 다시 돌리면 끝난 에폭 다음부터 이어 학습한다
  (옵티마이저 모멘텀은 새로 시작, lr 스케줄·셔플 순서는 이어짐). 끝나면 <out>/merged (LoRA 합친 전체 모델 + 프로세서) → evaluate / export_onnx 입력.
- 보고서 (YOLO 처럼): <out>/metrics.csv 에 쌓고 <out>/report.html 을 계속 다시 쓴다 (브라우저로 열어 두면 된다).
  --val 을 주면 에폭마다 검증 손실 + 판단(select/hold) 정답률도 적는다.
"""
import argparse
import atexit
import json
import os
import random
import shutil
import time
from pathlib import Path

os.environ.setdefault("PYTORCH_CUDA_ALLOC_CONF", "expandable_segments:True")

import evaluate
import report
import smol
import torch
from peft import LoraConfig, PeftModel, get_peft_model
from tqdm.auto import tqdm


class _Help(argparse.RawDescriptionHelpFormatter, argparse.ArgumentDefaultsHelpFormatter):
    pass


def latest_step_checkpoint(out):
    root = Path(out) / "checkpoints"
    if not root.exists():
        return None
    items = []
    for path in root.glob("step_*"):
        try:
            items.append((int(path.name.split("_")[1]), path))
        except (IndexError, ValueError):
            continue
    return max(items, default=(0, None))[1]


class _VlmRows(torch.utils.data.Dataset):
    """이미지 열기·프로세서 전처리를 worker 프로세스에서 한다 (GPU와 겹치기)."""

    def __init__(self, rows, processor):
        self.rows = rows
        self.processor = processor

    def __len__(self):
        return len(self.rows)

    def __getitem__(self, index):
        row = self.rows[index]
        inputs = smol.encode(self.processor, smol.open_image(row["image"]), row["question"], row["answer"])
        return {k: v for k, v in inputs.items()}


def _identity(batch):
    return batch[0]


def _make_collate(pad_id):
    """샘플 dict들을 패딩해 batch 로 만든다 (right padding)."""
    def _collate(batch):
        max_len = max(item["input_ids"].shape[-1] for item in batch)
        out = {}
        for key, fill in (("input_ids", pad_id), ("attention_mask", 0), ("labels", -100)):
            if key not in batch[0]:
                continue
            padded = torch.full((len(batch), max_len), fill, dtype=torch.long)
            for n, item in enumerate(batch):
                seq = item[key]
                padded[n, : seq.shape[-1]] = seq[0]
            out[key] = padded
        for key in batch[0]:
            if key in out:
                continue
            tensors = [item[key] for item in batch]
            if all(torch.is_tensor(t) for t in tensors):
                out[key] = torch.cat(tensors, dim=0)
        return out
    return _collate


def _worker_init(_):
    torch.set_num_threads(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=_Help)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--model", default=smol.BASE_MODEL, help="베이스 모델 (HF id 또는 로컬 경로)")
    parser.add_argument("--epochs", type=int, default=2, help="학습 에폭 수")
    parser.add_argument("--lr", type=float, default=2e-4, help="학습률")
    parser.add_argument("--batch", type=int, default=8, help="한 번에 GPU로 보내는 샘플 수")
    parser.add_argument("--accum", type=int, default=1, help="기울기 누적 (batch × accum)")
    parser.add_argument("--rank", type=int, default=16, help="LoRA rank")
    parser.add_argument("--limit", type=int, default=0, help="앞에서 N개만 (빠른 확인용)")
    parser.add_argument("--threads", type=int, default=0, help="CPU 스레드 수 (0=자동)")
    parser.add_argument("--workers", type=int, default=8, help="전처리 DataLoader worker 수 (0=메인 프로세스)")
    parser.add_argument("--amp", choices=("auto", "bf16", "none"), default="auto",
                        help="CUDA autocast (auto=bf16)")
    parser.add_argument("--device", default="auto", help="auto | cpu | cuda | cuda:0 | mps (auto: CUDA→MPS→CPU)")
    parser.add_argument("--seed", type=int, default=0, help="난수 시드")
    parser.add_argument("--save-every", type=int, default=100,
                        help="N optimizer step마다 체크포인트 (0=끄기, accum=8이면 100 step = 800샘플)")
    parser.add_argument("--keep-checkpoints", type=int, default=10,
                        help="최근 N개 체크포인트만 유지 (0=전부)")
    parser.add_argument("--resume", choices=("auto", "step", "epoch", "none"), default="auto",
                        help="auto=최신 step → epoch, none=처음부터")
    parser.add_argument("--val", type=Path, help="검증 jsonl (vqa.py). 에폭마다 손실·판단 정답률")
    parser.add_argument("--val-limit", type=int, default=64, help="검증 손실에 쓸 문항 수")
    parser.add_argument("--val-generate", type=int, default=24, help="답을 생성해 판단을 채점할 select 문항 수")
    args = parser.parse_args()
    args.batch = max(1, args.batch)
    args.accum = max(1, args.accum)
    args.workers = max(0, args.workers)
    args.device = smol.resolve_device(args.device)
    amp = str(args.device).startswith("cuda") and args.amp != "none"
    if str(args.device).startswith("cuda"):
        torch.backends.cudnn.benchmark = True
        torch.backends.cuda.matmul.allow_tf32 = True
        torch.set_float32_matmul_precision("high")
    print(f"[train] device={smol.describe_device(args.device)} "
          f"batch={args.batch} accum={args.accum} workers={args.workers} amp={'bf16' if amp else 'off'}", flush=True)

    if args.threads > 0:
        torch.set_num_threads(args.threads)
    torch.manual_seed(args.seed)
    rows = [json.loads(line) for line in args.data.open()]
    if args.limit:
        rows = rows[: args.limit]
    processor, net = smol.load(args.model, args.device)
    done_file = args.out / "adapter" / "epoch.txt"
    done = int(done_file.read_text()) if done_file.exists() else 0
    ckpt_path = latest_step_checkpoint(args.out) if args.resume in ("auto", "step") else None
    trainer = None
    if ckpt_path is not None:
        trainer = torch.load(ckpt_path / "trainer.pt", map_location=args.device, weights_only=False)
        net = PeftModel.from_pretrained(net, ckpt_path / "adapter", is_trainable=True)
        print(f"[train] step 체크포인트 {ckpt_path.name} 에서 이어 학습", flush=True)
    elif done and args.resume != "none":
        net = PeftModel.from_pretrained(net, args.out / "adapter", is_trainable=True)
        print(f"[train] {done} 에폭까지 끝난 adapter 에서 이어 학습", flush=True)
    else:
        net = get_peft_model(net, LoraConfig(
            r=args.rank, lora_alpha=args.rank * 2, lora_dropout=0.05,
            # v1 은 attention(q/k/v/o)만 → 늘 "없음"으로 쏠리고 bbox IoU 0. 새 출력 형식(bbox 숫자)을 배우게 MLP 도 연다.
            target_modules=r".*text_model.*\.(q_proj|k_proj|v_proj|o_proj|gate_proj|up_proj|down_proj)"))
    net.print_trainable_parameters()
    optimizer = torch.optim.AdamW([p for p in net.parameters() if p.requires_grad], lr=args.lr)
    batches_per_epoch = -(-len(rows) // args.batch)
    steps_per_epoch = -(-batches_per_epoch // args.accum)
    total = args.epochs * steps_per_epoch
    scheduler = torch.optim.lr_scheduler.LambdaLR(optimizer, lambda s: max(0.0, 1.0 - s / max(1, total)))
    args.out.mkdir(parents=True, exist_ok=True)
    if trainer is not None:
        optimizer.load_state_dict(trainer["optimizer"])
        scheduler.load_state_dict(trainer["scheduler"])
        resume_step = int(trainer.get("step", 0))
        resume_epoch = int(trainer.get("epoch", 1))
        resume_sample = int(trainer.get("sample", 0))
        resume_running = float(trainer.get("running", 0.0))
        resume_elapsed = float(trainer.get("elapsed", 0.0))
        if resume_sample >= len(rows):  # 에폭 끝에서 저장한 체크포인트
            resume_epoch += 1
            resume_sample = 0
            resume_running = 0.0
            resume_elapsed = 0.0
        print(f"[train] resume step={resume_step} epoch={resume_epoch} sample={resume_sample}", flush=True)
    elif done and args.resume != "none":
        resume_epoch = done + 1
        resume_sample = 0
        resume_step = done * steps_per_epoch
        resume_running = 0.0
        resume_elapsed = 0.0
        for _ in range(resume_step - scheduler.last_epoch):
            scheduler.step()
        print(f"[train] {done} 에폭 완료 → {resume_epoch} 에폭부터", flush=True)
    else:
        resume_epoch, resume_sample, resume_step = 1, 0, 0
        resume_running = resume_elapsed = 0.0
    if trainer is not None:
        # 체크포인트 이후에 기록된(다시 학습할) metrics 행은 지워 중복을 막는다.
        ckpt_epoch = int(trainer.get("epoch", 1))
        ckpt_sample = int(trainer.get("sample", 0))
        metrics = args.out / "metrics.csv"
        if metrics.exists():
            lines = metrics.read_text().splitlines(keepends=True)
            kept = [lines[0]] if lines else []
            for line in lines[1:]:
                parts = line.split(",")
                try:
                    e = int(parts[1])
                    s = int(parts[3]) if parts[3] else 0
                except (IndexError, ValueError):
                    kept.append(line)
                    continue
                if e < ckpt_epoch or (e == ckpt_epoch and s <= ckpt_sample):
                    kept.append(line)
            metrics.write_text("".join(kept))
    elif done and args.resume != "none":  # 끝난 에폭 기록만 남긴다
        lines = (args.out / "metrics.csv").read_text().splitlines(keepends=True)
        (args.out / "metrics.csv").write_text(lines[0] + "".join(l for l in lines[1:] if int(l.split(",")[1]) <= done))
    else:
        (args.out / "metrics.csv").unlink(missing_ok=True)
    (args.out / "config.json").write_text(json.dumps(
        {k: str(v) for k, v in vars(args).items()} | {"train_rows": len(rows), "resume_step": resume_step},
        ensure_ascii=False, indent=2))
    # 리포트가 "진행 중/끝/중단"을 구분할 수 있게 상태 파일을 남긴다.
    finished = False

    def _mark_interrupted():
        if not finished:
            report.set_status(args.out, "interrupted", phase="interrupted")

    atexit.register(_mark_interrupted)
    (args.out / "test_status.json").unlink(missing_ok=True)
    report.set_status(args.out, "running", phase="train")
    val_rows = [json.loads(line) for line in args.val.open()] if args.val else []

    def validate():
        net.eval()
        with torch.no_grad():
            losses = [net(**smol.encode(processor, smol.open_image(r["image"]), r["question"], r["answer"])
                          .to(args.device)).loss.item() for r in val_rows[: args.val_limit]]
        chosen = [r for r in val_rows if r["task"] == "select"][: args.val_generate]
        verdicts = [evaluate.judge(r, evaluate.parse(smol.generate(processor, net, smol.open_image(r["image"]),
                                                                   r["question"]))) for r in chosen]
        net.train()
        return (sum(losses) / max(1, len(losses)), sum(bool(v.get("decision")) for v in verdicts) / max(1, len(verdicts)),
                sum(v["parsed"] for v in verdicts) / max(1, len(verdicts)))

    def save_checkpoint(step_no, epoch_no, sample_no, loss_value, running_value, elapsed_value):
        path = args.out / "checkpoints" / f"step_{step_no:06d}"
        path.mkdir(parents=True, exist_ok=True)
        net.save_pretrained(path / "adapter")
        torch.save({"optimizer": optimizer.state_dict(), "scheduler": scheduler.state_dict(),
                    "step": step_no, "epoch": epoch_no, "sample": sample_no,
                    "loss": float(loss_value), "running": float(running_value),
                    "elapsed": float(elapsed_value), "epochs": args.epochs}, path / "trainer.pt")
        (path / "meta.json").write_text(json.dumps({
            "step": step_no, "epoch": epoch_no, "epochs": args.epochs,
            "sample": sample_no, "samples": len(rows), "loss": float(loss_value),
            "elapsed": float(elapsed_value), "save_every": args.save_every,
            "keep_checkpoints": args.keep_checkpoints, "model": args.model}, ensure_ascii=False, indent=2))
        if args.keep_checkpoints > 0:
            items = sorted((args.out / "checkpoints").glob("step_*"),
                           key=lambda p: int(p.name.split("_")[1]))
            for old in items[:-args.keep_checkpoints]:
                shutil.rmtree(old, ignore_errors=True)
        tqdm.write(f"[train] checkpoint step {step_no} → {path}")

    pad_id = processor.tokenizer.pad_token_id
    if pad_id is None:
        pad_id = processor.tokenizer.eos_token_id or 0
    collate = _make_collate(pad_id)

    rng = random.Random(args.seed)
    step = resume_step
    last_saved = -1
    for epoch in range(args.epochs):
        rng.shuffle(rows)  # 건너뛰는 에폭도 섞어야 이어 학습할 때 순서가 같다
        if epoch + 1 < resume_epoch:
            continue
        start_i = resume_sample if epoch + 1 == resume_epoch else 0
        net.train()
        if start_i:
            running, started = resume_running, time.time() - resume_elapsed
        else:
            running, started = 0.0, time.time()
        epoch_rows = rows[start_i:]
        if args.workers > 0:
            source = torch.utils.data.DataLoader(
                _VlmRows(epoch_rows, processor), batch_size=args.batch, shuffle=False,
                num_workers=args.workers, collate_fn=collate,
                pin_memory=args.device.startswith("cuda"),
                persistent_workers=True, prefetch_factor=2, worker_init_fn=_worker_init)
        else:
            def _iter_rows():
                buf = []
                for row in epoch_rows:
                    inputs = smol.encode(processor, smol.open_image(row["image"]), row["question"], row["answer"])
                    buf.append({k: v for k, v in inputs.items()})
                    if len(buf) == args.batch:
                        yield collate(buf)
                        buf = []
                if buf:
                    yield collate(buf)
            source = _iter_rows()
        bar = tqdm(total=len(rows), initial=start_i,
                   desc=f"epoch {epoch + 1}/{args.epochs}", unit="img", dynamic_ncols=True)
        i = start_i
        micro = 0
        for inputs in source:
            batch_n = inputs["input_ids"].shape[0]
            i += batch_n
            micro += 1
            inputs = {k: v.to(args.device, non_blocking=True) for k, v in inputs.items()}
            if amp:
                with torch.autocast("cuda", dtype=torch.bfloat16):
                    loss = net(**inputs).loss / args.accum
            else:
                loss = net(**inputs).loss / args.accum
            loss.backward()
            running += loss.item() * args.accum * batch_n
            bar.update(batch_n)
            if micro % args.accum == 0 or i == len(rows):
                torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
                optimizer.step()
                scheduler.step()
                optimizer.zero_grad()
                step += 1
                if step % 10 == 0 or i == len(rows):
                    rate = (time.time() - started) / i
                    left = (args.epochs - epoch - 1) * len(rows) + len(rows) - i
                    bar.set_postfix(loss=f"{running / i:.4f}", lr=f"{scheduler.get_last_lr()[0]:.1e}",
                                    s=f"{rate:.2f}s")
                    tqdm.write(f"[train] epoch {epoch + 1}/{args.epochs} {i}/{len(rows)} "
                               f"loss {running / i:.4f} ({rate:.2f}s/샘플, 남은 ~{left * rate / 60:.0f}분)")
                    report.append(args.out, {"time": round(time.time()), "epoch": epoch + 1, "epochs": args.epochs,
                                             "sample": i, "samples": len(rows), "loss": round(running / i, 5),
                                             "lr": scheduler.get_last_lr()[0], "sec_per_sample": round(rate, 3),
                                             "eta_min": round(left * rate / 60)})
                    report.write_report(args.out)
                if args.save_every > 0 and step % args.save_every == 0:
                    save_checkpoint(step, epoch + 1, i, running / i, running, time.time() - started)
                    last_saved = step
        bar.close()
        net.save_pretrained(args.out / "adapter")
        done_file.write_text(str(epoch + 1))
        if val_rows:
            report.set_status(args.out, "running", phase="validation")
            val_loss, decision, parsed = validate()
            print(f"[train] epoch {epoch + 1} 검증 손실 {val_loss:.4f} 판단 {decision:.1%} JSON {parsed:.1%}", flush=True)
            report.append(args.out, {"time": round(time.time()), "epoch": epoch + 1, "epochs": args.epochs,
                                     "val_loss": round(val_loss, 5), "val_decision": round(decision, 4),
                                     "val_json": round(parsed, 4)})
            report.write_report(args.out)
            report.set_status(args.out, "running", phase="train")
        if args.save_every > 0 and step != last_saved:
            save_checkpoint(step, epoch + 1, len(rows), running / len(rows), running, time.time() - started)
            last_saved = step
    merged = net.merge_and_unload()
    merged.save_pretrained(args.out / "merged")
    processor.save_pretrained(args.out / "merged")
    finished = True
    report.set_status(args.out, "done", phase="done")
    print(f"[train] 끝 → {args.out / 'merged'}")


if __name__ == "__main__":
    main()
