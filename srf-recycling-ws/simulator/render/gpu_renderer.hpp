#pragma once

// 카메라 렌더 백엔드 고르기: GPU 가 있으면 GPU (OpenGL), 없으면 CPU 래스터 (scene_renderer.cpp render()).
//   순서 (사용자 2026-12-09: cuda → gpu → mps → cpu):
//     ① cuda: EGL 의 NVIDIA 장치 (EGL_NV_device_cuda — 화면 없이)  ② gpu: 다른 하드웨어 EGL 장치 (Intel · AMD, 소프트웨어 렌더는 뺀다)
//     ③ mps: macOS CGL (Apple M1 등, OpenGL 이 Metal 위에서 돈다 — 빌드만 맞춰 둠, 맥에서 확인 안 함)  ④ cpu
//   CUDA 로 직접 그리지는 않는다 — 삼각형 그리기는 OpenGL 이 GPU 를 쓰는 길이고, CUDA 장치는 그 NVIDIA GPU 를 고르는 기준이다
//   SRF_RECYCLING_WS_CAMERA_RENDER=cpu 이면 늘 CPU, gpu 이면 GPU 를 못 쓸 때 로그를 크게 남긴다 (기본 auto).
//   빛 · 재질 · 투명 · 슈퍼샘플 · 비네팅 · 채도 · 잡음은 CPU 렌더와 같은 식이다 (마무리는 resolve_supersampled 를 같이 쓴다).
//   GL 문맥은 부른 스레드마다 하나 만든다 — 카메라 렌더 워커 스레드에서 부른다.
#include <string>
#include <vector>

#include "render/scene_renderer.hpp"

namespace srf_recycling_ws::sim::render {

// 그리고 쓴 백엔드 이름을 돌려준다 ("cuda: <장치>" · "gpu: …" · "mps: …" · "cpu")
std::string render_camera(const Camera& camera, const std::vector<Instance>& instances, const Lighting& lighting, Frame& frame,
                          const RenderOptions& options = {});

}  // namespace srf_recycling_ws::sim::render
