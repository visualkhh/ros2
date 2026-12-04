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


_cuda12_ready = False


def use_cuda12_onnxruntime():
    """CUDA 12 용 onnxruntime-gpu 가 tools/.ort-cuda12 에 있으면 그것을 쓴다 (없으면 아무것도 안 한다).

    기본 인덱스의 최신 onnxruntime-gpu (1.32 ~) 는 CUDA 13 을 요구하는데 torch 는 cu128 (CUDA 12.8) 이라 둘이 어긋나, CUDA 제공자가 못 만들어지고 CPU 로 내려간다.
    그래서 CUDA 12 용 빌드 (1.26.0) 를 tools/.ort-cuda12 에 따로 설치해 두고 (pip install --target, 학습 venv 는 건드리지 않는다),
    같은 환경의 nvidia/*/lib (torch 가 가져온 cuBLAS·cuDNN 12) 를 미리 올려 둔다. onnxruntime.preload_dlls 는 lib 하위 폴더를 못 찾아 쓸 수 없다.
    onnxruntime 을 import 하기 전에 불러야 한다. shortcut: 경로는 이 저장소 구조 (tools/.ort-cuda12) 와 CUDA 12 라이브러리 이름에 묶여 있다.
    """
    global _cuda12_ready
    if _cuda12_ready:
        return
    _cuda12_ready = True
    import ctypes
    import glob
    import os
    import sys
    from pathlib import Path
    target = Path(__file__).resolve().parents[2] / "tools" / ".ort-cuda12"
    if not (target / "onnxruntime").is_dir():
        return
    sys.path.insert(0, str(target))
    for site in sys.path:
        nvidia = Path(site) / "nvidia"
        if not nvidia.is_dir():
            continue
        for name in ("cuda_runtime", "cuda_nvrtc", "nvjitlink", "cublas", "cufft", "curand", "cusparse", "cusolver", "cudnn"):  # 의존 순서
            for so in sorted(glob.glob(os.path.join(str(nvidia), name, "lib", "lib*.so.[0-9]*"))):
                try:
                    ctypes.CDLL(so, mode=ctypes.RTLD_GLOBAL)
                except OSError:
                    pass  # 못 올리면 CUDA 제공자가 안 만들어질 뿐이다 (CPU 로 폴백)
        break


def ort_providers(device="auto"):
    """onnxruntime InferenceSession 에 넘길 providers. 설치되지 않은 제공자는 뺀다."""
    use_cuda12_onnxruntime()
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
    # 기본(kNextPowerOfTwo + cuDNN EXHAUSTIVE)은 KV 캐시처럼 매 스텝 크기가 바뀌면 VRAM 을 2 배씩 미리 잡아 둔다 → 다른 서버(Ollama)가 못 올라온다
    cuda = {"arena_extend_strategy": "kSameAsRequested", "cudnn_conv_algo_search": "HEURISTIC"}
    return [(p, cuda) if p == "CUDAExecutionProvider" else p for p in providers]


def session_options(threads=0, spin=True):
    import onnxruntime as ort
    options = ort.SessionOptions()
    if threads > 0:
        options.intra_op_num_threads = threads
    if not spin:
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
    return options


# 이 모듈을 import 하는 서버들은 onnxruntime 을 그 뒤에 import 한다: 그 전에 CUDA 12 용 빌드를 우선하게 해 둔다
# (ort_providers() 안에서 부르기엔 늦다 — 서버가 먼저 import onnxruntime 을 하면 기본 빌드 (CUDA 13 용) 가 고정된다)
use_cuda12_onnxruntime()
