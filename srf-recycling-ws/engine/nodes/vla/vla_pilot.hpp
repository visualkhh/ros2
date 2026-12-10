#pragma once

#include <array>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "nodes/detect/perception.hpp"
#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

// VLA 집기 노드 (SmolVLA, ml/vla/serve_smolvla.py — pa200 GPU):
//   action vla_pick (goal·feedback·result = String JSON). mission_manager 가 집기에서 부른다 (정책 pick.vla.enabled)
//     goal   {"task": vla_pick_task(종류) (vla_task.hpp — 학습 지시문과 같게), "url": "http://pa200.local:8766/act", "execute_steps": 5, "timeout_s": 40, "hz": 10,
//             "target_xyz": [x, y, z] 대상 가운데 (base_link, m — 검출 · 트래킹) — pick 모델은 꼭}
//     result {"ok": 행동이 done 을 냈다, "reason": done|timeout|server|camera|target|cancel, "steps", "requests", "mean_ms", "format"}
//   모델 꼴 (ml/vla/to_lerobot.py FORMATS) 은 집기를 시작할 때 서버 GET /health 의 "format" 으로 안다:
//     pick (집기만 — 몸은 서 있다): 영상 realsense + color 에 맞춘 depth (640x360 16UC1, 여기서 TF · 화각으로 정렬) · pi 없음
//       state 9 = 관절 4 · 그리퍼 · 그리퍼 전류 · 대상 xyz. 행동 = 관절 4 · 그리퍼 · done — 바퀴 명령 (cmd_vel_recycle) 은 아예 안 낸다
//     v10 (그 밖): camera/color · camera/depth/image_rect_raw (raw) · pi_camera · state 13 (관절 5 · 전류 5 · odom v w · 앞 ±20° 라이다 최소 (3 m 까지)) · 바퀴도
//   topic vla_pilot/status (String JSON, 래치): {"state": idle|running, "task", "url", "steps", "requests", "mean_ms", "req_at" epoch ms, "req_ms", "res_body" 마지막 요청 · 응답 원문, "last": 마지막 결과, "stats": {"requests", "responses", "mean_ms"} 켜진 뒤 누계,
//                                                    "servers": {서버 주소: /health (name · models · loading)}
//   service vla_pilot/model (String JSON {"url", "name"}): 그 서버의 모델을 바꾼다 (POST /model) — 정책 파일 (artifacts/configs/policy/mission) 의 pick.vla.url 마다, 노드가 3 s 마다 잰다} — viz 분리수거 탭
//   행동: 서버가 한 번에 50 개 (10 Hz 로 5 초치) [v, w, j1~4, grip, done] → hz 로 차례로 실행
//     v,w → cmd_vel_recycle · j1~4,grip → arm_joint_command_mission (joint_state_mux 50 — MoveIt 보다 앞)
//     묶음에서 execute_steps 개를 쓰면 그때 관측으로 다시 묻는다. 묻는 동안 남은 행동을 이어 실행하고,
//     새 묶음이 오면 관측을 찍은 뒤 지난 칸만큼 건너뛰어 갈아탄다 (서버 왕복 0.3 s 동안 멈추지 않게)
namespace srf_recycling_ws {

using VlaAction = std::array<double, 8>;  // v, w, j1, j2, j3, j4, grip, done

// 서버 요청 (multipart: info JSON + realsense · pi · depth 영상 그대로 — jpeg · rgb8 · 16UC1 은 서버가 푼다). pi 가 nullptr 이면 (pick) 그 부분을 뺀다
struct VlaRequest {
  std::string content_type, body;
};
VlaRequest vla_request(const std::string& task, const std::vector<double>& state, const srf::msgs::Image& realsense, const srf::msgs::Image* pi,
                       const srf::msgs::Image& depth);
// pick 꼴 state 9 (to_lerobot FORMATS["pick"]): joints = 위치 5 · 전류 5 (joint1~4, gripper), offset 을 뺀 (학습 팔 기준) 관절 4 · 그리퍼 · 그리퍼 전류 · 대상 xyz
std::vector<double> vla_pick_state(const std::array<double, 10>& joints, const std::array<double, 4>& offset, const std::array<double, 3>& target);
// frame 의 raw depth 를 color 에 맞춘 16UC1 (color 크기, 시범 depth_aligned 와 같은 align_depth_to_color). depth 가 16UC1 이 아니면 nullopt
std::optional<srf::msgs::Image> vla_aligned_depth(const detector::Frame& frame);
// 서버 답 {"actions": [[8 개 v, w, j1~4, grip, done] 또는 6 개 (pick: j1~4, grip, done → v · w 0)], …]} → 행동 묶음. 틀리면 nullopt 와 error
std::optional<std::vector<VlaAction>> parse_vla_reply(const std::string& body, std::string& error);
// 앞 ±20° 라이다 최소 거리 (3 m 까지 — 학습 데이터와 같게). 점이 없으면 3
double vla_front_m(const srf::msgs::LaserScan& scan);

class VlaPilot final : public srf::Node {
 public:
  // offset_path: artifacts/configs/calibration/offset/<real|sim>_vla_gripper_offset.json — vla_joint_offset_rad (집기마다 다시 읽는다)
  // camera · color_frame · depth_frame: pick 모델의 depth 정렬 (object_detector 와 같은 화각 · TF 프레임)
  explicit VlaPilot(srf::Context& context, std::string offset_path = "", detector::CameraModel camera = {},
                    std::string color_frame = "camera_color_optical_frame", std::string depth_frame = "camera_depth_optical_frame");
  ~VlaPilot() override;

  VlaPilot(const VlaPilot&) = delete;
  VlaPilot& operator=(const VlaPilot&) = delete;

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using Handle = srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>;
  struct Reply {
    double obs_time = 0.0;  // 관측을 찍은 로봇 시간
    std::optional<std::vector<VlaAction>> actions;
    std::string error;
    double ms = 0.0;
  };

  srf::msgs::String run(Handle& handle);
  // 지금 관측으로 요청을 넣는다 (requester_ 가 보낸다). target 이 있으면 pick 꼴
  bool ask(const std::string& url, const std::string& task, const std::optional<std::array<double, 3>>& target, std::string& error);
  void send(const VlaAction& a, bool wheels);
  void stop_base();
  // 진행을 적고 status 를 낸다 (health_ 스레드는 servers_ 만 고치고 publish_status())
  void progress(const std::string& state, const std::string& task, const std::string& url, int steps, int requests, double mean_ms);
  void publish_status();
  srf::Json progress_ = srf::Json::object();  // state · task · url · steps · requests · mean_ms (mutex_)
  std::string last_ = "null";                 // 마지막 결과 JSON (mutex_)
  std::set<std::string> applied_;             // model.json 모델을 보낸 VLA 서버 (health 스레드만)
  std::string servers_ = "{}";                // 정책 파일의 VLA 서버마다 /health (mutex_)
  std::thread health_;                        // 3 s 마다 서버 /health — 브라우저가 아니라 로봇이 닿는지

  srf::Subscription<srf::msgs::Image> color_subscription_, depth_subscription_, pi_subscription_;
  srf::Subscription<srf::msgs::JointState> joint_subscription_;
  srf::Subscription<srf::msgs::Odometry> odom_subscription_;
  srf::Subscription<srf::msgs::LaserScan> scan_subscription_;
  std::mutex mutex_;
  std::shared_ptr<const srf::msgs::Image> color_, depth_, pi_;
  std::optional<std::array<double, 10>> joints_;  // 위치 5 · 전류 5 (joint1~4, gripper_left_joint)
  std::string offset_path_;
  detector::CameraModel camera_;
  std::string color_frame_, depth_frame_;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  std::array<double, 4> joint_offset_{};  // 실기 팔 = VLA 팔 + 이것 (joint1~4, rad) — 학습 (시뮬) 팔과 실기 팔 영점 차이를 다시 학습하지 않고 메운다
  double odom_v_ = 0.0, odom_w_ = 0.0, front_m_ = 3.0;

  // 요청 스레드 하나 (keep-alive 연결을 이어 쓴다 — WiFi 에서 연결마다 0.3 s 더 걸렸다)
  std::thread requester_;
  std::condition_variable cv_;
  struct Pending {
    std::string url;
    VlaRequest request;
    double obs_time = 0.0;
  };
  std::optional<Pending> pending_;  // 보낼 것 (mutex_)
  std::optional<Reply> reply_;      // 온 것 (mutex_)
  bool busy_ = false;               // 보내는 중
  double req_at_ms_ = 0.0, req_ms_ = 0.0;
  long requests_ = 0, responses_ = 0;  // 켜진 뒤 /act 요청 · 행동을 받은 응답 (mutex_)
  double response_ms_ = 0.0;           // 받은 응답 왕복 합 (mutex_)
  std::string res_body_;               // 마지막 응답 원문 (8 KB 까지, 실패면 오류) (mutex_)  // 마지막 요청 시각 (벽시계 epoch ms) · 그 왕복 (ms) (mutex_)
  bool closing_ = false;

  std::unique_ptr<Server> server_;
};

}  // namespace srf_recycling_ws
