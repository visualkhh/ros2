#pragma once

// 미션 정책: 판단에 쓰는 문턱 · 시간 · 속도 · 거리 · 기능 켜고 끄기를 코드 밖 YAML 로 (사용자 지시 2026-12-08:
//   "정책을 바꿀 때마다 소스 코드를 고치지 말고 정책 파일을 읽어 처리하게"). 로봇 사양 (팔 링크 · 관절 한계 · 카메라 화각) 은 코드에 둔다.
//
//   artifacts/policy/mission/schema.yaml  — 항목 · 형 · 기본값 · 범위 · 설명 (JSON Schema 방식)
//   artifacts/policy/mission/<이름>.yaml   — 값. "extends: 다른이름" (또는 [a, b]) 으로 부모를 먼저 읽고 깊이 덮어쓴다
//
// 분리수거 명령마다 다시 읽는다 (빌드 · 배포 없이 파일만 고치고 다시 시작). 읽은 정책 이름 · 이어진 파일 · 기본값과 다른 값을 로그에 남긴다.

#include <array>
#include <string>
#include <utility>
#include <vector>

#include "srf/util/json.hpp"

namespace srf_recycling_ws {

using Table = std::vector<std::vector<double>>;

// 기본값은 schema.yaml 의 default 와 같아야 한다 (tests/test_mission_policy.cpp 가 맞춰 본다)
struct MissionPolicy {
  std::string name = "default";
  struct Search {
    double see_range_m = 1.2;            // 이 안에 찾는 물체 마커가 있으면 찾았다
    int max_tries = 6;                   // 한 탐색 점에서 한 종류를 이만큼 못 집으면 다음 탐색 점으로
    double first_detect_wait_s = 2.0;    // 시작 때 첫 검출이 마커를 올릴 시간
    double candidate_match_m = 0.25;     // 지금 프레임 검출 ↔ 마커 짝짓기 거리
    double ghost_match_m = 0.20;         // 헛것 (여러 번 못 집은 자리) 으로 보는 거리
    int ghost_min_count = 3;
    double look_speed = 2.0;             // 둘러볼 때 팔 속도 배율
    double look_pan_rad = 2.6;           // 둘러볼 때 joint1 끝
    Table look_heights{{-0.8, -0.3, 1.1}, {-0.5, -0.3, 1.3}, {-0.2, -0.3, 1.5}};  // joint2 · 3 · 4 세 단
    int look_steps = 10;                 // 끝에서 끝을 몇 걸음으로
    double look_pause_s = 0.15;          // 걸음마다 검출 기다림
    bool body_half_turn = true;          // 팔로 못 본 쪽이 있으면 몸을 반 바퀴
    double body_turn_speed = 0.5;        // rad/s
  } search;
  struct Head {
    std::array<double, 4> look_pose{0.0, -1.0, 0.3, 0.7};  // 다닐 때 팔 자세 (joint1~4)
    double pan_limit_rad = 1.4;
    Table tilt_table{{0.22, 1.18}, {0.27, 1.06}, {0.32, 0.97}, {0.37, 0.91}, {0.42, 0.84}, {0.52, 0.75}, {0.62, 0.67}, {0.82, 0.58}};  // [거리 m, joint4]
    double tilt_min = 0.5, tilt_max = 1.7;
    bool aim_marker_while_driving = true;  // 대상에 가는 동안 고개를 마커 쪽으로
    double aim_range_m = 1.5;
    bool search_tilt_sweep = true;         // 탐색 중 수평 ~ 발밑을 천천히 훑는다
    double search_sweep_period_s = 8.0;
    double search_tilt_low = 0.7, search_tilt_high = 1.7;
  } head;
  struct Drive {
    double stall_s = 20.0;               // 이만큼 stall_move_m 도 못 움직이면 그만
    double stall_move_m = 0.05;
    double spin_limit_deg = 360.0;       // spin_radius_m 안에서 이만큼 넘게 돌면 그 목표는 그만
    double spin_radius_m = 0.30;
    double stuck_backoff_m = 0.12;       // 갇혔을 때 물러나기
    int stuck_retries = 2;
    double carry_blocked_backoff_m = 0.25;
    double low_obstacle_backoff_m = 0.20;
    double wall_backoff_m = 0.12;
    double cell_edge_margin_m = 0.08;    // cell 가장자리 이 안이면 벽
    double near_goal_m = 0.35;
    double corridor_halfwidth_m = 0.15;  // 몸 앞 통로 반폭
    double stop_x_m = 0.33;              // 이보다 가까이 막으면 세우고 치운다
  } drive;
  struct Clear {
    double sweep_x_m = 0.17;
    double push_spot_m = 0.15;
    int max_same_spot = 3;
    double box_height_m = 0.205;
  } clear;
  struct Approach {
    double standoff_m = 0.40;            // 물체 가운데에서 설 거리
    std::vector<double> turns_rad{0.0, 0.35, -0.35, 0.0};  // 못 집을 때마다 다가가는 방향
    double jitter_rad = 0.15;
    double arrived_m = 0.12;             // 설 자리가 이만큼 가까우면 안 간다
    bool direct_if_in_eye = true;        // 지금 눈에 보이면 설 자리로 돌지 않고 바로 lock on
    double in_eye_match_m = 0.25;
    bool close_backup = true;            // 몸 가까이 것은 Nav2 대신 돌고 물러난다
    double close_margin_m = 0.20;        // standoff + 이 안이면 가깝다
    double close_turn_rad = 0.6;         // 이보다 옆이면 몸을 돈다
    double turn_speed = 0.5;
  } approach;
  struct Lockon {
    double deadline_s = 12.0;
    bool far_extend = true;              // 멀리서 보며 다가가는 동안은 시간을 쓰지 않는다
    double far_gap_m = 0.20;
    double deadline_max_s = 40.0;
    double gate_m = 0.25;                // 기억한 자리 이 안에 보이면 그 물체
    double gate_unseen_m = 0.45;         // 한 번도 못 봤고 놓친 뒤
    double other_marker_m = 0.15;        // 그 자리에 다른 마커가 있으면 다른 물체
    double jump_m = 0.08;                // 본 뒤 이만큼 튀면 놓침으로 (jump_frames 장 잇달으면 받는다)
    int jump_frames = 3;
    double lost_stare_s = 0.6;           // 놓치면 서서 본다
    double lost_marker_check_s = 1.5;    // 마커가 지워졌으면 그만
    double lost_give_up_s = 6.0;
    double lost_backoff_s = 0.8;         // 가까이서 놓치면 물러난다
    double marker_refresh_m = 0.40;
    bool retarget = false;               // 기억한 자리에 없으면 지금 보이는 물품으로 갈아탄다 (12-08 실기 lock on 8% — 끔)
    double retarget_range_m = 1.0;
    double pick_x_m = 0.23;              // 물체 가운데가 이 거리면 팔이 바닥까지 닿는다
    double arrive_y_m = 0.03, arrive_gap_m = 0.03, blocked_gap_m = 0.12;
    double stuck_s = 3.0, stuck_move_m = 0.02, stuck_backoff_m = 0.10;
    double near_vote_m = 0.20;          // 집는 자리 이 안에서 본 종류를 센다
    int vote_min = 2;                   // 이만큼 보면 그 종류로
    double tilt_gain = 0.4, tilt_bias_limit = 0.35;
    double sweep_amp_rad = 0.25, sweep_period_s = 3.0;
    double turn_gain = 2.0, max_wz = 0.6;
    double turn_only_bearing_rad = 0.45, drive_bearing_rad = 0.25;
    double approach_gain = 0.5, max_vx = 0.10, min_vx = 0.015, creep_vx = 0.03;
    double turn_room_m = 0.28;
    double release_wait_s = 0.6;         // mux 에서 mission 입력이 풀리게 (timeout 0.5)
  } lockon;
  struct Pick {
    double empty_grip = -0.008;          // 닫은 뒤 이보다 작으면 끝까지 닫혔다
    double hold_current_a = 0.30;        // 쥠 판단 전류
    double grip_open = 0.019, grip_closed = -0.010;
    double arm_fast = 3.0, arm_sweep = 2.0;
    double lying_height_m = 0.08, lying_elongation = 1.6;
    double max_top_m = 0.13, max_top_pet_m = 0.19;  // 이보다 높으면 벽이 섞였다
    bool wall_scrape = true;
    double wall_gap_m = 0.12, scrape_pull_m = 0.12;
    bool lying_realign = true;           // 누운 것은 긴 축 끝으로 다시 붙는다
    int realign_max = 2;
    double realign_off_rad = 0.35;
    double angle_confidence_min = 0.5;
    double standing_top_m = 0.08, standing_grip_below_m = 0.04, standing_max_z_m = 0.12;
    double lie_z_min_m = 0.008, lie_z_max_m = 0.03;
    double pre_grasp_m = 0.08;
    double wrist_standing_deg = 88.0, wrist_lying_deg = 60.0;
    double finger_stuck_m = 0.010;
    std::vector<double> side_steps_m{0.0, 0.015, -0.015, 0.03, -0.03};
    double floor_check_s = 3.0, floor_match_m = 0.06;
    struct Align {
      bool enabled = true;               // 그리퍼 사이 시야로 맞춘다
      int max_iters = 6;
      double accept_px = 30.0, reject_px = 250.0, category_bonus_px = 80.0;
      double step_m = 0.03, total_m = 0.06, gain = 0.7;
    } align;
    struct Vla {
      bool enabled = false;              // 집기를 VLA (action vla_pick → pa200 SmolVLA 서버) 로
      std::string url = "http://pa200.local:8766/act";
      int execute_steps = 5;             // 행동 묶음 (50 칸) 에서 이만큼 쓰고 다시 묻는다
      double hz = 10.0;                  // 행동 주기 (학습 데이터 10 Hz)
      double timeout_s = 40.0;
      bool fallback = true;              // VLA 로 못 집으면 스크립트 집기 (lock on 부터)
    } vla;
  } pick;
  struct Deliver {
    double bin_stop_m = 0.17;
    double square_back_m = 0.30;
    double over_margin_m = 0.06;
    double inside_margin_m = 0.01;
    double backoff_m = 0.30;
    double default_bin_height_m = 0.25;
  } deliver;
};

// 필드마다 f(경로, 값&) — 읽기 · 기본값 맞춰 보기 · 로그가 같은 목록을 쓴다
template <class P, class F>
void visit_policy(P& p, F&& f) {
  f("search.see_range_m", p.search.see_range_m);
  f("search.max_tries", p.search.max_tries);
  f("search.first_detect_wait_s", p.search.first_detect_wait_s);
  f("search.candidate_match_m", p.search.candidate_match_m);
  f("search.ghost_match_m", p.search.ghost_match_m);
  f("search.ghost_min_count", p.search.ghost_min_count);
  f("search.look_speed", p.search.look_speed);
  f("search.look_pan_rad", p.search.look_pan_rad);
  f("search.look_heights", p.search.look_heights);
  f("search.look_steps", p.search.look_steps);
  f("search.look_pause_s", p.search.look_pause_s);
  f("search.body_half_turn", p.search.body_half_turn);
  f("search.body_turn_speed", p.search.body_turn_speed);
  f("head.look_pose", p.head.look_pose);
  f("head.pan_limit_rad", p.head.pan_limit_rad);
  f("head.tilt_table", p.head.tilt_table);
  f("head.tilt_min", p.head.tilt_min);
  f("head.tilt_max", p.head.tilt_max);
  f("head.aim_marker_while_driving", p.head.aim_marker_while_driving);
  f("head.aim_range_m", p.head.aim_range_m);
  f("head.search_tilt_sweep", p.head.search_tilt_sweep);
  f("head.search_sweep_period_s", p.head.search_sweep_period_s);
  f("head.search_tilt_low", p.head.search_tilt_low);
  f("head.search_tilt_high", p.head.search_tilt_high);
  f("drive.stall_s", p.drive.stall_s);
  f("drive.stall_move_m", p.drive.stall_move_m);
  f("drive.spin_limit_deg", p.drive.spin_limit_deg);
  f("drive.spin_radius_m", p.drive.spin_radius_m);
  f("drive.stuck_backoff_m", p.drive.stuck_backoff_m);
  f("drive.stuck_retries", p.drive.stuck_retries);
  f("drive.carry_blocked_backoff_m", p.drive.carry_blocked_backoff_m);
  f("drive.low_obstacle_backoff_m", p.drive.low_obstacle_backoff_m);
  f("drive.wall_backoff_m", p.drive.wall_backoff_m);
  f("drive.cell_edge_margin_m", p.drive.cell_edge_margin_m);
  f("drive.near_goal_m", p.drive.near_goal_m);
  f("drive.corridor_halfwidth_m", p.drive.corridor_halfwidth_m);
  f("drive.stop_x_m", p.drive.stop_x_m);
  f("clear.sweep_x_m", p.clear.sweep_x_m);
  f("clear.push_spot_m", p.clear.push_spot_m);
  f("clear.max_same_spot", p.clear.max_same_spot);
  f("clear.box_height_m", p.clear.box_height_m);
  f("approach.standoff_m", p.approach.standoff_m);
  f("approach.turns_rad", p.approach.turns_rad);
  f("approach.jitter_rad", p.approach.jitter_rad);
  f("approach.arrived_m", p.approach.arrived_m);
  f("approach.direct_if_in_eye", p.approach.direct_if_in_eye);
  f("approach.in_eye_match_m", p.approach.in_eye_match_m);
  f("approach.close_backup", p.approach.close_backup);
  f("approach.close_margin_m", p.approach.close_margin_m);
  f("approach.close_turn_rad", p.approach.close_turn_rad);
  f("approach.turn_speed", p.approach.turn_speed);
  f("lockon.deadline_s", p.lockon.deadline_s);
  f("lockon.far_extend", p.lockon.far_extend);
  f("lockon.far_gap_m", p.lockon.far_gap_m);
  f("lockon.deadline_max_s", p.lockon.deadline_max_s);
  f("lockon.gate_m", p.lockon.gate_m);
  f("lockon.gate_unseen_m", p.lockon.gate_unseen_m);
  f("lockon.other_marker_m", p.lockon.other_marker_m);
  f("lockon.jump_m", p.lockon.jump_m);
  f("lockon.jump_frames", p.lockon.jump_frames);
  f("lockon.lost_stare_s", p.lockon.lost_stare_s);
  f("lockon.lost_marker_check_s", p.lockon.lost_marker_check_s);
  f("lockon.lost_give_up_s", p.lockon.lost_give_up_s);
  f("lockon.lost_backoff_s", p.lockon.lost_backoff_s);
  f("lockon.marker_refresh_m", p.lockon.marker_refresh_m);
  f("lockon.retarget", p.lockon.retarget);
  f("lockon.retarget_range_m", p.lockon.retarget_range_m);
  f("lockon.pick_x_m", p.lockon.pick_x_m);
  f("lockon.arrive_y_m", p.lockon.arrive_y_m);
  f("lockon.arrive_gap_m", p.lockon.arrive_gap_m);
  f("lockon.blocked_gap_m", p.lockon.blocked_gap_m);
  f("lockon.stuck_s", p.lockon.stuck_s);
  f("lockon.stuck_move_m", p.lockon.stuck_move_m);
  f("lockon.stuck_backoff_m", p.lockon.stuck_backoff_m);
  f("lockon.near_vote_m", p.lockon.near_vote_m);
  f("lockon.vote_min", p.lockon.vote_min);
  f("lockon.tilt_gain", p.lockon.tilt_gain);
  f("lockon.tilt_bias_limit", p.lockon.tilt_bias_limit);
  f("lockon.sweep_amp_rad", p.lockon.sweep_amp_rad);
  f("lockon.sweep_period_s", p.lockon.sweep_period_s);
  f("lockon.turn_gain", p.lockon.turn_gain);
  f("lockon.max_wz", p.lockon.max_wz);
  f("lockon.turn_only_bearing_rad", p.lockon.turn_only_bearing_rad);
  f("lockon.drive_bearing_rad", p.lockon.drive_bearing_rad);
  f("lockon.approach_gain", p.lockon.approach_gain);
  f("lockon.max_vx", p.lockon.max_vx);
  f("lockon.min_vx", p.lockon.min_vx);
  f("lockon.creep_vx", p.lockon.creep_vx);
  f("lockon.turn_room_m", p.lockon.turn_room_m);
  f("lockon.release_wait_s", p.lockon.release_wait_s);
  f("pick.empty_grip", p.pick.empty_grip);
  f("pick.hold_current_a", p.pick.hold_current_a);
  f("pick.grip_open", p.pick.grip_open);
  f("pick.grip_closed", p.pick.grip_closed);
  f("pick.arm_fast", p.pick.arm_fast);
  f("pick.arm_sweep", p.pick.arm_sweep);
  f("pick.lying_height_m", p.pick.lying_height_m);
  f("pick.lying_elongation", p.pick.lying_elongation);
  f("pick.max_top_m", p.pick.max_top_m);
  f("pick.max_top_pet_m", p.pick.max_top_pet_m);
  f("pick.wall_scrape", p.pick.wall_scrape);
  f("pick.wall_gap_m", p.pick.wall_gap_m);
  f("pick.scrape_pull_m", p.pick.scrape_pull_m);
  f("pick.lying_realign", p.pick.lying_realign);
  f("pick.realign_max", p.pick.realign_max);
  f("pick.realign_off_rad", p.pick.realign_off_rad);
  f("pick.angle_confidence_min", p.pick.angle_confidence_min);
  f("pick.standing_top_m", p.pick.standing_top_m);
  f("pick.standing_grip_below_m", p.pick.standing_grip_below_m);
  f("pick.standing_max_z_m", p.pick.standing_max_z_m);
  f("pick.lie_z_min_m", p.pick.lie_z_min_m);
  f("pick.lie_z_max_m", p.pick.lie_z_max_m);
  f("pick.pre_grasp_m", p.pick.pre_grasp_m);
  f("pick.wrist_standing_deg", p.pick.wrist_standing_deg);
  f("pick.wrist_lying_deg", p.pick.wrist_lying_deg);
  f("pick.finger_stuck_m", p.pick.finger_stuck_m);
  f("pick.side_steps_m", p.pick.side_steps_m);
  f("pick.floor_check_s", p.pick.floor_check_s);
  f("pick.floor_match_m", p.pick.floor_match_m);
  f("pick.align.enabled", p.pick.align.enabled);
  f("pick.align.max_iters", p.pick.align.max_iters);
  f("pick.align.accept_px", p.pick.align.accept_px);
  f("pick.align.reject_px", p.pick.align.reject_px);
  f("pick.align.category_bonus_px", p.pick.align.category_bonus_px);
  f("pick.align.step_m", p.pick.align.step_m);
  f("pick.align.total_m", p.pick.align.total_m);
  f("pick.align.gain", p.pick.align.gain);
  f("pick.vla.enabled", p.pick.vla.enabled);
  f("pick.vla.url", p.pick.vla.url);
  f("pick.vla.execute_steps", p.pick.vla.execute_steps);
  f("pick.vla.hz", p.pick.vla.hz);
  f("pick.vla.timeout_s", p.pick.vla.timeout_s);
  f("pick.vla.fallback", p.pick.vla.fallback);
  f("deliver.bin_stop_m", p.deliver.bin_stop_m);
  f("deliver.square_back_m", p.deliver.square_back_m);
  f("deliver.over_margin_m", p.deliver.over_margin_m);
  f("deliver.inside_margin_m", p.deliver.inside_margin_m);
  f("deliver.backoff_m", p.deliver.backoff_m);
  f("deliver.default_bin_height_m", p.deliver.default_bin_height_m);
}

struct PolicyLoad {
  MissionPolicy policy;
  std::vector<std::string> chain;     // 읽은 파일 (부모 → 자식)
  std::vector<std::string> warnings;  // 모르는 키 · 형 · 범위 밖 (그 값은 기본값)
  std::vector<std::string> changed;   // 기본값과 다른 값 "경로=값"
};

// dir/name.yaml 을 extends 를 따라 읽어 dir/schema.yaml 로 검사한다. 파일이 없거나 깨졌으면 std::runtime_error
PolicyLoad load_mission_policy(const std::string& dir, const std::string& name);
// schema.yaml 의 default 로 채운 정책 (+ schema 에 없는 필드 · 기본값이 코드와 다른 필드)
std::pair<MissionPolicy, std::vector<std::string>> policy_from_schema(const std::string& dir);
// 깊이 덮어쓰기: 객체는 키마다, 나머지 (목록 포함) 는 통째로
srf::Json merge_policy(const srf::Json& base, const srf::Json& over);

}  // namespace srf_recycling_ws
