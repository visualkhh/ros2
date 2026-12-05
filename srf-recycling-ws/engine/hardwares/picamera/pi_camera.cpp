#include "pi_camera.hpp"

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <thread>

extern char** environ;

namespace srf_recycling_ws {

namespace {

constexpr std::size_t kMaxBuffer = 8u << 20;  // 이보다 쌓이면 프레임 경계를 잃은 것 → 버린다
constexpr double kFresh = 3.0;                // s: 이 안에 프레임이 와야 연결로 본다

}  // namespace

void JpegFrameSplitter::push(const std::uint8_t* data, std::size_t size) {
  buffer_.insert(buffer_.end(), data, data + size);
  if (buffer_.size() > kMaxBuffer) buffer_.clear();
}

std::optional<std::vector<std::uint8_t>> JpegFrameSplitter::pop() {
  const auto find = [&](std::uint8_t marker, std::size_t from) {
    for (std::size_t i = from; i + 1 < buffer_.size(); ++i) {
      if (buffer_[i] == 0xFF && buffer_[i + 1] == marker) return i;
    }
    return buffer_.size();
  };
  const std::size_t start = find(0xD8, 0);
  if (start == buffer_.size()) {
    // 마커가 없으면 다 버리되, 마지막 바이트가 FF 면 다음 push 의 D8 과 이어질 수 있어 남긴다
    const bool tail = !buffer_.empty() && buffer_.back() == 0xFF;
    buffer_.erase(buffer_.begin(), buffer_.end() - (tail ? 1 : 0));
    return std::nullopt;
  }
  const std::size_t end = find(0xD9, start + 2);
  if (end == buffer_.size()) {
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(start));  // 앞 쓰레기만 버린다
    return std::nullopt;
  }
  std::vector<std::uint8_t> frame(buffer_.begin() + static_cast<std::ptrdiff_t>(start),
                                  buffer_.begin() + static_cast<std::ptrdiff_t>(end + 2));
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(end + 2));
  return frame;
}

struct RpicamCamera::Impl {
  Options options;
  std::atomic<bool> stopping{false};
  std::atomic<pid_t> child{-1};
  bool warned = false;  // 실행 실패는 한 번만 알린다 (2 s 마다 다시 시도하므로)
  std::thread worker;
  mutable std::mutex mutex;
  std::optional<PiCameraFrame> latest;  // 아직 take 하지 않은 것
  std::uint64_t frames = 0;
  std::chrono::steady_clock::time_point last_frame{};

  double age() const {
    if (frames == 0) return 0.0;
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - last_frame).count();
  }

  // rpicam-vid 를 띄워 stdout 을 읽는 fd 를 돌려준다. 실패하면 -1.
  int spawn() {
    int fds[2];
    if (pipe(fds) != 0) return -1;
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, fds[1], STDOUT_FILENO);
    posix_spawn_file_actions_addopen(&actions, STDERR_FILENO, "/dev/null", O_WRONLY, 0);  // rpicam 의 INFO 로그가 많다
    posix_spawn_file_actions_addclose(&actions, fds[0]);
    posix_spawn_file_actions_addclose(&actions, fds[1]);
    std::vector<std::string> args = {options.command, "-t", "0", "-n", "--flush", "--codec", "mjpeg",
                                     // IMX219: 모드를 안 고르면 400x300 요청에 640x480 센서 모드(중앙 crop)가 잡혀 화각이 좁다.
                                     // 1640x1232 = 센서 전체 화각을 2x2 binning 한 4:3 모드.
                                     "--mode", "1640:1232",
                                     "--width", std::to_string(options.width), "--height", std::to_string(options.height),
                                     "--framerate", std::to_string(options.fps), "--quality", std::to_string(options.quality),
                                     "-o", "-"};
    std::vector<char*> argv;
    for (auto& a : args) argv.push_back(a.data());
    argv.push_back(nullptr);
    pid_t pid = -1;
    const int rc = posix_spawnp(&pid, options.command.c_str(), &actions, nullptr, argv.data(), environ);
    posix_spawn_file_actions_destroy(&actions);
    close(fds[1]);
    if (rc != 0) {
      close(fds[0]);
      if (!warned) {
        warned = true;
        std::fprintf(stderr, "[pi_camera] %s 를 실행하지 못했다 (rpicam-apps 설치?): %d — 2 s 마다 다시 시도한다\n", options.command.c_str(), rc);
      }
      return -1;
    }
    child = pid;
    return fds[0];
  }

  void reap() {
    const pid_t pid = child.exchange(-1);
    if (pid > 0) {
      kill(pid, SIGTERM);
      waitpid(pid, nullptr, 0);
    }
  }

  void run() {
    std::vector<std::uint8_t> chunk(64 * 1024);
    while (!stopping) {
      const int fd = spawn();
      if (fd >= 0) {
        JpegFrameSplitter splitter;
        while (!stopping) {
          const ssize_t n = read(fd, chunk.data(), chunk.size());
          if (n <= 0) break;  // 자식이 죽었다 (stop() 이 SIGTERM 을 보내도 여기로 온다)
          splitter.push(chunk.data(), static_cast<std::size_t>(n));
          while (auto frame = splitter.pop()) {
            // 찍은 시각: rpicam-vid 의 센서 시각은 stdout 으로 오지 않아 받은 시각 (시스템 시각) 을 쓴다
            const double arrived = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
            std::lock_guard<std::mutex> lock(mutex);
            latest = PiCameraFrame{std::move(*frame), arrived};
            ++frames;
            last_frame = std::chrono::steady_clock::now();
          }
        }
        close(fd);
        reap();
      }
      for (int i = 0; i < 20 && !stopping; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
};

RpicamCamera::RpicamCamera() : RpicamCamera(Options{}) {}

RpicamCamera::RpicamCamera(Options options) : impl_(std::make_unique<Impl>()) { impl_->options = std::move(options); }

RpicamCamera::~RpicamCamera() { stop(); }

void RpicamCamera::start() {
  if (impl_->worker.joinable()) return;
  impl_->stopping = false;
  impl_->worker = std::thread([this] { impl_->run(); });
}

void RpicamCamera::stop() {
  if (!impl_->worker.joinable()) return;
  impl_->stopping = true;
  if (const pid_t pid = impl_->child.load(); pid > 0) kill(pid, SIGTERM);  // 막힌 read 를 EOF 로 깨운다
  impl_->worker.join();
  impl_->reap();
}

bool RpicamCamera::is_connected() const { return stats().running; }

std::optional<PiCameraFrame> RpicamCamera::take() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  auto out = std::move(impl_->latest);
  impl_->latest.reset();
  return out;
}

PiCameraStats RpicamCamera::stats() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  PiCameraStats s;
  s.frames = impl_->frames;
  s.age = impl_->age();
  s.running = impl_->frames > 0 && s.age <= kFresh;
  return s;
}

int RpicamCamera::width() const { return impl_->options.width; }
int RpicamCamera::height() const { return impl_->options.height; }

}  // namespace srf_recycling_ws
