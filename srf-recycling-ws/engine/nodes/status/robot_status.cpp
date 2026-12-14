#include "robot_status.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <utility>
#include <vector>

#include "lds03_srf/lds_device.hpp"
#include "opencr_srf/opencr_device.hpp"
#include "srf/util/strings.hpp"
#include "srf/msgs.hpp"
#include "srf/qos.hpp"

namespace srf_recycling_ws {

namespace {


void add_value(srf::msgs::DiagnosticStatus& status, const std::string& key, const std::string& value) {
  status.values.push_back(srf::msgs::KeyValue{key, value});
}

}  // namespace

RobotStatus::RobotStatus(srf::Context& context, opencr_srf::OpenCrDevice& opencr, lds03_srf::LdsDevice* lidar)
    : Node(context, "robot_status"), opencr_(opencr), lidar_(lidar),
      diagnostics_period_(declare_parameter<double>("diagnostics_period", 1.0,
                                                    [](double value) { return value > 0.0; })),
      data_timeout_(declare_parameter<double>("data_timeout", 2.0,
                                              [](double value) { return value > 0.0; })),
      arm_torque_on_start_(declare_parameter<bool>("arm_torque_on_start", true)) {
  last_diagnostics_ = now();
  last_arm_status_ = now();
  // 부팅 직후 토크가 꺼져 있으면 팔이 중력으로 떨어진다. 기본은 현재 자세를 잡게 한다.
  if (arm_torque_on_start_.value()) {
    opencr_.set_arm_torque(true);
  }
  create_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>(
      "arm/set_torque", [this](const srf::msgs::SetBoolRequest& request) {
        opencr_.set_arm_torque(request.data);
        return srf::msgs::SetBoolResponse{true, request.data ? "torque on" : "torque off"};
      });
  // 관절별 토크 (사용자 2026-12-10: 토크 먹힌 관절만 따로) — "1,0,,1," = joint1~4 · 그리퍼 (1 켬 · 0 끔 · 빈칸 그대로)
  create_service<srf::msgs::String, srf::msgs::TriggerResponse>(
      "arm/set_torque_joints", [this](const srf::msgs::String& request) {
        std::array<int, 5> on{-1, -1, -1, -1, -1};
        std::stringstream stream(request.data);
        std::string field;
        for (std::size_t i = 0; i < on.size() && std::getline(stream, field, ','); ++i) {
          if (field == "1" || field == "0") on[i] = field == "1";
          else if (!field.empty()) return srf::msgs::TriggerResponse{false, "칸마다 1 · 0 · 빈칸 (joint1~4, 그리퍼): " + request.data};
        }
        opencr_.set_arm_torque_joints(on);
        return srf::msgs::TriggerResponse{true, "torque " + request.data};
      });
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "arm/stop", [this](const srf::msgs::TriggerRequest&) {
        const opencr_srf::ArmStatus arm = opencr_.arm_status();
        if (!arm.present) {
          return srf::msgs::TriggerResponse{false, "arm status 없음"};
        }
        opencr_.write_arm(arm.position);
        return srf::msgs::TriggerResponse{true, "현재 자세 유지"};
      });
  create_service<srf::msgs::BuzzerRequest, srf::msgs::BuzzerResponse>(
      "buzzer", [this](const srf::msgs::BuzzerRequest& request) {
        if (request.frequency <= 0 || request.duration <= 0) {
          return srf::msgs::BuzzerResponse{false, "frequency/duration은 0보다 커야 한다"};
        }
        {
          std::lock_guard<std::mutex> lock(melody_mutex_);
          melody_active_ = false;
        }
        opencr_.buzzer(request.frequency, request.duration);
        return srf::msgs::BuzzerResponse{true, "buzzer"};
      });
  create_service<srf::msgs::String, srf::msgs::TriggerResponse>(
      "buzzer/melody", [this](const srf::msgs::String& request) {
        if (!play_melody(request.data)) {
          return srf::msgs::TriggerResponse{
              false, "melody: mario_death|success|party|alarm|beep"};
        }
        return srf::msgs::TriggerResponse{true, "melody " + request.data};
      });
  create_service<srf::msgs::ArmResetRequest, srf::msgs::ArmResetResponse>(
      "arm/reset", [this](const srf::msgs::ArmResetRequest& request) {
        std::array<bool, 5> mask{};
        const std::string text = request.target;
        if (text.empty() || text == "all" || text == "*") {
          mask.fill(true);
        } else {
          std::stringstream stream(text);
          std::string token;
          while (std::getline(stream, token, ',')) {
            const std::size_t begin = token.find_first_not_of(" \t");
            const std::size_t end = token.find_last_not_of(" \t");
            if (begin == std::string::npos) {
              continue;
            }
            token = token.substr(begin, end - begin + 1);
            if (token == "all" || token == "*") {
              mask.fill(true);
            } else if (token == "joint1" || token == "1" || token == "11") {
              mask[0] = true;
            } else if (token == "joint2" || token == "2" || token == "12") {
              mask[1] = true;
            } else if (token == "joint3" || token == "3" || token == "13") {
              mask[2] = true;
            } else if (token == "joint4" || token == "4" || token == "14") {
              mask[3] = true;
            } else if (token == "gripper" || token == "grip" || token == "5" || token == "15") {
              mask[4] = true;
            }
          }
        }
        opencr_.reboot_arm(mask);
        logger().info("팔 리셋(AR): j1=%d j2=%d j3=%d j4=%d grip=%d", mask[0], mask[1], mask[2],
                      mask[3], mask[4]);
        return srf::msgs::ArmResetResponse{true, "arm reset"};
      });
  logger().info("로봇 %s: OpenCR=%s, LDS-03=%s", "turtlebot3_waffle_pi",
                opencr_.port().c_str(), (lidar_ != nullptr) ? lidar_->port().c_str() : "없음");
  logger().info("OpenCR IMU는 켠 뒤 2초 동안 가만히 둬야 자이로 편향을 잡는다");
  // main loop와 무관하게 진단/arm_status를 주기적으로 발행한다.
  poll_timer_ = create_timer(0.1, [this] { poll(); });
  melody_timer_ = create_timer(0.02, [this] { melody_tick(); });
  play_subscription_ = subscribe<srf::msgs::String>("buzzer/play", [this](const srf::msgs::String& m) { (void)play_melody(m.data); });
}

bool RobotStatus::play_melody(const std::string& name) {
  std::vector<MelodyNote> notes;
  if (name == "mario_death") {
    // Super Mario Bros. death jingle (RTTTL smbdeath, tempo 90)
    notes = {
        {1047, 80}, {1047, 80}, {1047, 80}, {0, 320},  {988, 160}, {1397, 160},
        {0, 160},   {1397, 160}, {1397, 240}, {1319, 240}, {1175, 160}, {1047, 160},
        {0, 160},   {659, 160},  {0, 160},   {523, 160},
    };
  } else if (name == "success") {
    notes = {{523, 100}, {659, 100}, {784, 100}, {1047, 200}};
  } else if (name == "party") {
    // 쇼/파티용 8초 멜로디. 도-미-솔-도 상승을 두 번, 마지막에 롱톤.
    notes = {
        {523, 120}, {659, 120}, {784, 120}, {1047, 180}, {0, 60},
        {784, 120}, {1047, 120}, {1319, 180}, {0, 60},
        {1047, 120}, {1319, 120}, {1568, 240}, {0, 80},
        {1319, 120}, {1568, 120}, {2093, 300},
    };
  } else if (name == "alarm") {
    notes = {{880, 180}, {0, 80}, {880, 180}, {0, 80}, {880, 180}};
  } else if (name == "beep") {
    notes = {{2000, 150}};
  // 분리수거 미션 단계 소리 (사용자 지시 2026-12-08: 시작·끝·단계마다 귀로 구분) — 짧게 (≤ 0.6 s), 다음 소리가 오면 끊고 바꾼다
  //   시작·성공은 올라가고, 실패·끝은 내려가고, 진행 단계는 음 높이·횟수로 가른다
  } else if (name == "mission_start") {   // 시작: 도-미-솔 올라감
    notes = {{523, 110}, {659, 110}, {784, 160}};
  } else if (name == "mission_search") {  // 탐색: 낮은 삑 한 번
    notes = {{698, 90}};
  } else if (name == "mission_target") {  // 대상 정함 (마커로 고름): 삑삑
    notes = {{988, 70}, {0, 60}, {988, 70}};
  } else if (name == "mission_lockon") {  // lockon (서서 본다): 빠르게 세 번
    notes = {{1319, 50}, {0, 40}, {1319, 50}, {0, 40}, {1319, 50}};
  } else if (name == "mission_pick") {    // 집기 시작 (눈으로 붙었다): 높은 긴 삑
    notes = {{1568, 200}};
  } else if (name == "mission_grab") {    // 쥐었다: 올라가는 두 음
    notes = {{1047, 90}, {1568, 150}};
  } else if (name == "mission_deliver") { // 넣으러 간다: 솔-도 내려감 (짧게)
    notes = {{784, 90}, {523, 130}};
  } else if (name == "mission_dropped") { // 통에 넣었다: 도-미-솔-도
    notes = {{523, 90}, {659, 90}, {784, 90}, {1047, 220}};
  } else if (name == "mission_skip") {    // 못 했다 · 넘긴다: 낮고 긴 음
    notes = {{330, 300}};
  } else if (name == "mission_forget") {  // 마커 자리에 없다 (마커 지움): 라-미 내려감
    notes = {{440, 120}, {330, 180}};
  } else if (name == "mission_home") {    // 처음 자리로: 솔-미-도 내려감
    notes = {{784, 110}, {659, 110}, {523, 160}};
  } else if (name == "mission_done") {    // 다 했다: 도-미-솔-도-미 올라감
    notes = {{523, 100}, {659, 100}, {784, 100}, {1047, 100}, {1319, 300}};
  } else if (name == "mission_fail") {    // 미션 실패·중지로 끝: 솔-도 낮게 두 번
    notes = {{392, 200}, {0, 80}, {262, 400}};
  } else {
    return false;
  }
  std::lock_guard<std::mutex> lock(melody_mutex_);
  melody_ = std::move(notes);
  melody_index_ = 0;
  melody_next_ = now();
  melody_active_ = true;
  return true;
}

void RobotStatus::melody_tick() {
  std::lock_guard<std::mutex> lock(melody_mutex_);
  if (!melody_active_) {
    return;
  }
  const double current = now();
  if (current < melody_next_) {
    return;
  }
  if (melody_index_ >= melody_.size()) {
    melody_active_ = false;
    return;
  }
  const MelodyNote note = melody_[melody_index_++];
  if (note.frequency_hz > 0) {
    opencr_.buzzer(note.frequency_hz, note.duration_ms);
  }
  melody_next_ = current + static_cast<double>(note.duration_ms) / 1000.0 + 0.02;
}

void RobotStatus::poll() {
  const double current = now();
  if (current - last_diagnostics_ >= diagnostics_period_.value()) {
    publish_diagnostics();
    last_diagnostics_ = current;
  }
  if (current - last_arm_status_ >= 0.5) {
    publish_arm_status();
    last_arm_status_ = current;
  }
}

void RobotStatus::publish_arm_status() {
  const opencr_srf::ArmStatus arm = opencr_.arm_status();
  std::string text = "present=";
  text += arm.present ? "1" : "0";
  text += ";err=";
  for (std::size_t i = 0; i < arm.error.size(); ++i) {
    if (i != 0) {
      text += ",";
    }
    if (arm.error[i] < 0) {
      text += "x";
    } else {
      text += std::to_string(arm.error[i]);
    }
  }
  text += ";temp=";
  for (std::size_t i = 0; i < arm.temperature.size(); ++i) {
    if (i != 0) {
      text += ",";
    }
    if (!std::isfinite(arm.temperature[i])) {
      text += "x";
    } else {
      text += std::to_string(static_cast<int>(std::lround(arm.temperature[i])));
    }
  }
  text += ";pos=";
  for (std::size_t i = 0; i < arm.position.size(); ++i) {
    if (i != 0) {
      text += ",";
    }
    char buffer[24];
    if (!std::isfinite(arm.position[i])) {
      text += "x";
    } else {
      std::snprintf(buffer, sizeof(buffer), "%.3f", arm.position[i]);
      text += buffer;
    }
  }
  text += ";cur=";
  for (std::size_t i = 0; i < arm.current.size(); ++i) {
    if (i != 0) {
      text += ",";
    }
    char buffer[24];
    if (!std::isfinite(arm.current[i])) {
      text += "x";
    } else {
      std::snprintf(buffer, sizeof(buffer), "%.2f", arm.current[i]);
      text += buffer;
    }
  }
  publish("arm_status", srf::msgs::String{text}, srf::QOS_DEFAULT);
}

void RobotStatus::publish_diagnostics() {
  srf::msgs::DiagnosticArray array;
  array.header.stamp = now();

  const auto& opencr = opencr_;
  const double status_age = opencr.status_age();
  const auto board = opencr.status();
  srf::msgs::DiagnosticStatus drive;
  drive.name = "OpenCR";
  drive.hardware_id = "turtlebot3_waffle_pi";
  if (!opencr.is_connected()) {
    drive.level = 2;
    drive.message = "OpenCR가 연결되지 않았다";
  } else if (!board || status_age > data_timeout_.value()) {
    drive.level = 1;
    drive.message = board ? "OpenCR S 줄이 오래됐다" : "OpenCR S 줄을 아직 못 받았다";
  } else {
    drive.level = 0;
    drive.message = "ok";
  }
  add_value(drive, "connected", opencr.is_connected() ? "true" : "false");
  add_value(drive, "port", opencr.port());
  add_value(drive, "bad_lines", std::to_string(opencr.bad_lines()));
  add_value(drive, "errors", std::to_string(opencr.error_count()));
  add_value(drive, "last_error", opencr.last_error().empty() ? "-" : opencr.last_error());
  add_value(drive, "status_age", srf::strings::fixed(status_age));
  if (board) {
    add_value(drive, "battery", srf::strings::fixed(board->battery_voltage));
    add_value(drive, "left_temperature", srf::strings::fixed(board->left_temperature));
    add_value(drive, "right_temperature", srf::strings::fixed(board->right_temperature));
    add_value(drive, "left_current", srf::strings::fixed(board->left_current));
    add_value(drive, "right_current", srf::strings::fixed(board->right_current));
    add_value(drive, "uptime_ms", srf::strings::fixed(board->uptime_ms));
  }
  array.status.push_back(std::move(drive));

  srf::msgs::DiagnosticStatus lidar_status;
  lidar_status.name = "LDS-03";
  lidar_status.hardware_id = "turtlebot3_waffle_pi";
  if (lidar_ == nullptr) {
    lidar_status.level = 1;
    lidar_status.message = "라이다가 없다";
  } else {
    const auto& lidar = *lidar_;
    const double scan_age = lidar.scan_age();
    if (!lidar.is_connected()) {
      lidar_status.level = 2;
      lidar_status.message = "LDS-03가 연결되지 않았다";
    } else if (scan_age > data_timeout_.value()) {
      lidar_status.level = 1;
      lidar_status.message = "스캔이 오래됐다";
    } else {
      lidar_status.level = 0;
      lidar_status.message = "ok";
    }
    add_value(lidar_status, "connected", lidar.is_connected() ? "true" : "false");
    add_value(lidar_status, "port", lidar.port());
    add_value(lidar_status, "scans", std::to_string(lidar.scans()));
    add_value(lidar_status, "bad_packets", std::to_string(lidar.bad_packets()));
    add_value(lidar_status, "scan_age", srf::strings::fixed(scan_age));
  }
  array.status.push_back(std::move(lidar_status));
  publish("diagnostics", std::move(array));
}

}  // namespace srf_recycling_ws
