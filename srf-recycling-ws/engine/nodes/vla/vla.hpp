#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/manipulation/arm_chain.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

// VLA: 영상 + 지시 + 로봇 상태 → 로봇이 움직일 수 있는 모든 것 (바퀴 v·ω, 팔 j1-4, 그리퍼, 부저, 팔 속도).
//   4 Hz 로 관측(ml/vla/data.py 와 같은 29개 상태 + RGB + 깊이)을 sidecar(ml/vla/serve.py /act)에 보내
//   앞으로 8 스텝 행동 청크를 받아 replan_steps 만큼 실행하고 다시 묻는다.
//   대상 3D 는 goal 시작 때 odom 에 고정해 로봇이 움직여도 같은 물체를 가리키고, 바구니는 map_marker + TF.
//   어댑터(모델 밖): 속도·관절 한계로 자르고(잘린 값은 기록), 팔은 arm_command_controller 로 직접.
//   끝: 행동 청크가 멈춘 상태(바퀴 0, 관절 변화 없음)가 연속 2번 → 성공으로 보고. 시간 초과·취소는 실패.
//   pick 은 끝에 흔들어 보고(joint1 ±0.15) 그래도 쥐고 있어야 성공 (held: 시뮬레이터 진실값 / 실기 그리퍼 열림).
//   대체 동작(scripted grasp)도 teacher 와 같은 순서: 팔 앞으로 뻗기 → 위 → 내리기 → 쥐기 → 들기 → 흔들기.
//
// action:  vla/execute (goal String JSON {"step": VLM step (pick·place·press, ai/vocabulary.hpp),
//                                           "instruction"?: 없으면 ai::vla_instruction(step)}
//                         pick 은 step.target_xyz [x,y,z] (base_link, vlm/step 이 붙인다) 가 있어야 한다
//                       → feedback String JSON (4 Hz) → result String JSON {"ok",...})
// service: vla/stop (Trigger)
class Vla final : public srf::Node {
 public:
  struct Options {
    std::string url = "http://127.0.0.1:8765/act";
    std::string color_topic = "camera/color/image_raw";
    std::string depth_topic = "camera/depth/image_rect_raw";
    double period_s = 0.25;
    double timeout_s = 120.0;      // goal 하나 최대 시간
    double request_timeout_s = 20.0;
    std::size_t replan_steps = 4;  // 청크에서 실행할 스텝 수 (나머지는 버리고 새 관측으로)
    std::string urdf;              // 엔드이펙터 FK
  };

  Vla(srf::Context& context, Options options);
  ~Vla() override;

  Vla(const Vla&) = delete;
  Vla& operator=(const Vla&) = delete;

  void emergency_stop();

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using Handle = srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>;
  using Action = std::array<double, 9>;  // v, w, j1, j2, j3, j4, gripper, buzzer, arm_speed

  srf::msgs::String execute(Handle& handle);
  bool scripted_grasp(const srf::Json& state, double period, bool& buzzer_on, std::string& error);
  bool scripted_place(const srf::Json& state, double period, bool& buzzer_on, std::string& error);
  // 팔을 목표 관절로 (4 Hz 스텝, 속도 제한 보간). 닿으면 true
  bool move_arm(const std::array<double, 4>& goal, double grip, int max_steps, double period, bool& buzzer_on);
  bool shake(double period, bool& buzzer_on);
  std::optional<bool> held();
  srf::msgs::String handle_models(const srf::msgs::String& request);
  srf::msgs::String handle_model(const srf::msgs::String& request);
  std::optional<std::vector<Action>> request(const std::string& instruction, const srf::Json& state,
                                             std::string& error);
  std::optional<srf::Json> state_json(const std::optional<srf::msgs::Point>& target_odom, const std::string& bin,
                                        std::string& error);
  void apply(const Action& action, double duration, bool& buzzer_on, std::string& clipped);
  void stop_motion();
  bool switch_arm(bool manual, std::string& error);

  Options options_;
  std::optional<srf::manipulation::ArmChain> chain_;
  std::unique_ptr<Server> server_;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> truth_held_{false};
  std::atomic<bool> truth_seen_{false};  // 시뮬레이터 진실값이 있다 (실기는 없다)
  std::string truth_held_category_;
  std::mutex truth_mutex_;
  srf::Subscription<srf::msgs::String> truth_subscription_;

  std::mutex mutex_;
  srf::msgs::Image color_;
  srf::msgs::Image depth_;
  srf::msgs::JointState joints_;
  double odom_v_ = 0.0;
  double odom_w_ = 0.0;
  double front_ = 3.5;
  std::array<double, 5> commanded_{};  // 4Hz 위치 목표를 속도 제한으로 보간한 마지막 명령
  srf::msgs::MapMarkers markers_;
  bool color_seen_ = false, depth_seen_ = false, joints_seen_ = false, odom_seen_ = false;

  srf::Subscription<srf::msgs::Image> color_subscription_;
  srf::Subscription<srf::msgs::Image> depth_subscription_;
  srf::Subscription<srf::msgs::JointState> joints_subscription_;
  srf::Subscription<srf::msgs::Odometry> odom_subscription_;
  srf::Subscription<srf::msgs::LaserScan> scan_subscription_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
};

}  // namespace srf_recycling_ws
