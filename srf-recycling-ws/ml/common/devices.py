"""추론 장치 폴백 (torch 없이도 쓴다): cuda → gpu(mps·rocm·directml) → cpu.

  ort_providers("auto")  → onnxruntime 실행 제공자 목록 (설치된 것만, 마지막은 늘 CPU)
  --device 값: auto | cuda | gpu | mps | cpu. 지정한 장치가 없으면 다음 후보로 내려간다 (cuda → gpu → cpu).
  mps 는 Apple 의 GPU: torch 는 "mps", onnxruntime 은 CoreMLExecutionProvider 가 그 역할이다.
"""
CHOICES = ["auto", "cuda", "gpu", "mps", "cpu"]

# 장치 이름 → onnxruntime 실행 제공자 (앞의 것이 우선)
_PROVIDERS = {
    "cuda": ["CUDAExecutionProvider"],
    "mps": ["CoreMLExecutionProvider"],
    "gpu": ["CoreMLExecutionProvider", "ROCMExecutionProvider", "DmlExecutionProvider"],  # CUDA 가 아닌 GPU
    "cpu": ["CPUExecutionProvider"],
}
# 요청 → 시도 순서 (항상 cpu 로 끝난다)
_ORDER = {
    "auto": ["cuda", "gpu", "cpu"],
    "cuda": ["cuda", "gpu", "cpu"],
    "gpu": ["gpu", "cuda", "cpu"],
    "mps": ["mps", "gpu", "cpu"],
    "cpu": ["cpu"],
}


def ort_providers(device="auto"):
    """onnxruntime InferenceSession 에 넘길 providers. 설치되지 않은 제공자는 뺀다."""
    import onnxruntime as ort
    available = set(ort.get_available_providers())
    device = "cuda" if str(device).startswith("cuda") else (device or "auto")
    providers = []
    for name in _ORDER.get(device, ["cpu"]):
        for provider in _PROVIDERS[name]:
            if provider in available and provider not in providers:
                providers.append(provider)
    if "CPUExecutionProvider" not in providers:
        providers.append("CPUExecutionProvider")
    return providers


def session_options(threads=0, spin=True):
    import onnxruntime as ort
    options = ort.SessionOptions()
    if threads > 0:
        options.intra_op_num_threads = threads
    if not spin:
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
    return options
