"""SmolVLM2 공통: 모델·프로세서 불러오기, 프롬프트, 답 생성 (train / evaluate / export_onnx 가 같이 쓴다)."""
import os
from pathlib import Path

WS = Path(__file__).resolve().parents[2]  # srf-recycling-ws
os.environ.setdefault("HF_HOME", str(WS / "artifacts/ml/vlm/hf-cache"))

import torch  # noqa: E402
from PIL import Image  # noqa: E402
from transformers import AutoModelForImageTextToText, AutoProcessor  # noqa: E402

BASE_MODEL = "HuggingFaceTB/SmolVLM2-500M-Video-Instruct"


def resolve_device(device="auto"):
    """auto → CUDA → MPS(Apple) → CPU. 명시한 장치가 없으면 CPU로 fallback."""
    if not device or device == "auto":
        if torch.cuda.is_available():
            return "cuda"
        mps = getattr(torch.backends, "mps", None)
        if mps is not None and mps.is_available():
            return "mps"
        return "cpu"
    if str(device).startswith("cuda") and not torch.cuda.is_available():
        print(f"[device] CUDA 없음 → CPU fallback ({device})", flush=True)
        return "cpu"
    if device == "mps":
        mps = getattr(torch.backends, "mps", None)
        if mps is None or not mps.is_available():
            print("[device] MPS 없음 → CPU fallback", flush=True)
            return "cpu"
    return device


def describe_device(device):
    if str(device).startswith("cuda") and torch.cuda.is_available():
        return f"{device} ({torch.cuda.get_device_name(0)})"
    return str(device)


def load(model=BASE_MODEL, device="auto"):
    device = resolve_device(device)
    processor = AutoProcessor.from_pretrained(model)
    # vlm_server.py 와 같다: 512 타일 하나 (이미지 토큰 64개). 쪼개기는 CPU 시간만 n배로 늘린다.
    processor.image_processor.do_image_splitting = False
    net = AutoModelForImageTextToText.from_pretrained(model, dtype=torch.float32).to(device)
    return processor, net


def conversation(question, answer=None):
    turns = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": question}]}]
    if answer is not None:
        turns.append({"role": "assistant", "content": [{"type": "text", "text": answer}]})
    return turns


def encode(processor, image, question, answer=None):
    """answer 가 있으면 학습용: labels 는 답 토큰만 (질문·이미지 토큰은 -100)."""
    prompt = processor.apply_chat_template(conversation(question), add_generation_prompt=True, tokenize=False)
    if answer is None:
        return processor(text=prompt, images=[image], return_tensors="pt")
    full = processor.apply_chat_template(conversation(question, answer), tokenize=False)
    inputs = processor(text=full, images=[image], return_tensors="pt")
    # 프롬프트 길이를 구하려고 같은 이미지를 두 번 처리하지 않는다.
    # 텍스트만 토크나이즈해서 이미지 토큰이 몇 개 늘었는지 더한다.
    text_full = processor.tokenizer(full, add_special_tokens=False)["input_ids"]
    text_prompt = processor.tokenizer(prompt, add_special_tokens=False)["input_ids"]
    if text_full[: len(text_prompt)] == text_prompt:
        prompt_len = len(text_prompt) + (inputs["input_ids"].shape[1] - len(text_full))
    else:  # 채팅 템플릿이 바뀌면 예전처럼 이미지로 한 번 더 확인한다
        prompt_len = processor(text=prompt, images=[image], return_tensors="pt")["input_ids"].shape[1]
    labels = inputs["input_ids"].clone()
    labels[:, :prompt_len] = -100
    inputs["labels"] = labels
    return inputs


def open_image(path):
    return Image.open(path).convert("RGB")


# 보이는 물체 목록(detect) 답이 가장 길다 (학습 데이터 최대 약 630 글자 ≈ 250 토큰). 128 로 자르면 JSON 이 끊긴다.
MAX_NEW_TOKENS = 384


@torch.inference_mode()
def generate(processor, net, image, question, max_new_tokens=MAX_NEW_TOKENS):
    inputs = encode(processor, image, question).to(net.device)
    out = net.generate(**inputs, max_new_tokens=max_new_tokens, do_sample=False)
    return processor.batch_decode(out[:, inputs["input_ids"].shape[1]:], skip_special_tokens=True)[0].strip()
