#pragma once

// 미션 정책: 판단에 쓰는 문턱 · 시간 · 속도 · 거리 · 기능 켜고 끄기를 코드 밖 YAML 로 (사용자 지시 2026-12-08:
//   "정책을 바꿀 때마다 소스 코드를 고치지 말고 정책 파일을 읽어 처리하게"). 로봇 사양 (팔 링크 · 관절 한계 · 카메라 화각) 은 코드에 둔다.
//
//   artifacts/configs/policy/mission/schema.yaml  — 항목 · 형 · 기본값 · 범위 · 설명 (JSON Schema 방식)
//   artifacts/configs/policy/mission/<이름>.yaml   — 값. "extends: 다른이름" (또는 [a, b]) 으로 부모를 먼저 읽고 깊이 덮어쓴다
//
// 분리수거 명령마다 다시 읽는다 (빌드 · 배포 없이 파일만 고치고 다시 시작). 읽은 정책 이름 · 이어진 파일 · 기본값과 다른 값을 로그에 남긴다.

#include <array>
#include <string>
#include <utility>
#include <vector>

#include "srf/util/json.hpp"

namespace srf_recycling_ws {

using Table = std::vector<std::vector<double>>;

// 팔 관절 한계 joint1~4 (rad, 정책이 아닌 로봇 사양 — 미션 · vla_pilot · engine.cpp 가 다 include 해서 여기 하나만): 넷 다 ±180°
//   (사용자 2026-12-10 "다 풀어봐" — 주행 자세 joint2 -118.6° 가 옛 한계 -1.79 에 잘렸다). joint1 은 펌웨어 ARM_WRAP_LIMIT_RAD (±162°) 가 따로 자른다
// joint4 (손목) 만 ROBOTIS 원래 한계 -1.79 ~ 2.04 rad (-102.6° ~ 117°) — 넘으면 그리퍼가 팔뚝 (link4) 에 닿는다 (사용자 2026-12-11)
constexpr std::array<double, 4> kArmLower{-3.141592653589793, -3.141592653589793, -3.141592653589793, -1.79};
constexpr std::array<double, 4> kArmUpper{3.141592653589793, 3.141592653589793, 3.141592653589793, 2.04};

// 기본값은 schema.yaml 의 default 와 같아야 한다 (tests/test_mission_policy.cpp 가 맞춰 본다)
struct MissionPolicy {
  std::string name = "default";
  struct Search {
    double see_range_m = 1.2;            // 이 안에 찾는 물체 마커가 있으면 찾았다
    int max_tries = 6;                   // 한 탐색 점에서 한 종류를 이만큼 못 집으면 다음 탐색 점으로
    double first_detect_wait_s = 2.0;    // 시작 때 첫 검출이 마커를 올릴 시간
    double known_first_m = 100.0;        // 탐색 점으로 가기 전에 이 안의 찍혀 있는 마커부터 간다 (0 = 탐색 1번부터 차례로)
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
  struct Track {  // 단계 1: 매니퓰레이터 오브젝트 tracking — 노란 + (그리퍼 사이) 에 가장 가까운 물체를 3D 로 겨눈다
    double acquire_px = 400.0;            // 처음 고를 때 + 에서 이 안의 상자만 (화면 1000 기준) — 화면 전체면 놓칠 때마다 먼 물체로 팔이 튀었다
    double match_m = 0.15;               // 이 안의 3D 자리면 같은 물체
    double near_px = 250.0;              // 또는 화면에서 + 에서 이 안이면 같은 물체 (겨눈 뒤에는 + 에 있다)
    double hold_s = 2.0;                 // 팔이 선 뒤 이만큼 보고 (3D 평균) 다시 겨눈다 — 이 동안 못 보면 놓는다
    double move_m = 0.02;                // 3D 자리가 이보다 덜 바뀌면 팔을 그대로 둔다
    double standoff_m = 0.30;            // 카메라 (손목 D435) 를 물체에서 이만큼 — 손끝은 카메라 → 손끝 거리만큼 덜 (depth 최소거리 · 화면 안)
    double pitch_deg = 60.0;             // 손목이 내려다보는 각 (0 수평 · 90 바로 아래) — 물체를 + 에 놓는 자세 중 이에 가까운 것
    double speed = 0.5;                  // 팔 속도 (MoveIt 비율)
    bool servo = true;                   // MoveIt 으로 서고 가기 대신 arm_servo 로 쉬지 않고 따라간다
    double window_s = 0.6;               // servo: 최근 이만큼 본 3D 가운데값으로 겨눈다
    double servo_gain = 0.3;             // 화면 서보: 틱 (50 ms) 마다 남은 오차의 이만큼 (사용자 2026-12-10 "너무 터프" — 0.7 → 0.3)
    double max_joint_speed = 0.3;        // 화면 서보: 관절 최고 속도 (rad/s, 1 → 0.3)
    double smooth = 0.25;                // 화면 서보: 새로 본 물체 자리를 이만큼만 섞는다 (깊이가 튀어도 팔이 덜 흔들린다, 0.6 → 0.25)
  } track;
  struct DriveTrack {  // 주행 트래킹 (skills/drive_track.cpp): 주행 자세 (cruise) 그대로 joint1 만 돌려 물체를 + 에 — 흔들림 최소 (사용자 2026-12-10)
    double deadband_deg = 2.0;           // + 에서 가로로 이 안이면 joint1 을 안 움직인다
    double smooth = 0.25;                // 틱 (50 ms) 마다 목표 각을 새 값 쪽으로 이만큼만 (저역 통과, 1 = 바로)
    double max_joint_speed = 0.5;        // joint1 최고 속도 (rad/s)
    double center_after_s = 3.0;         // 이만큼 못 보면 가운데 (cruise joint1) 로 — 그 전엔 기억한 자리 (odom) 를 겨눈다
    double center_speed = 0.2;           // 가운데로 돌아가는 joint1 속도 (rad/s)
  } drive_track;
  struct Head {
    double pan_limit_rad = 1.4;
    Table tilt_table{{0.22, 1.18}, {0.27, 1.06}, {0.32, 0.97}, {0.37, 0.91}, {0.42, 0.84}, {0.52, 0.75}, {0.62, 0.67}, {0.82, 0.58}};  // [거리 m, joint4]
    double tilt_min = 0.5, tilt_max = 1.2;  // 1.7 은 접힌 주행 자세에서 joint4 가 몸통에 걸려 과부하 (2026-12-14)
    bool aim_marker_while_driving = true;  // 대상에 가는 동안 고개를 마커 쪽으로
    double aim_range_m = 1.5;
    bool search_tilt_sweep = true;         // 탐색 중 수평 ~ 발밑을 천천히 훑는다
    double search_sweep_period_s = 8.0;
    double search_tilt_low = 0.7, search_tilt_high = 1.2;
    double dwell_gain = 1.0;               // 훑기 머무름: 속도 = 1 / (1 + gain · 점수)
    double dwell_hit = 1.0;                // 찾는 물체가 잡힌 칸: 검출 영상마다 +
    double dwell_empty = 0.2;              // 봤는데 빈 칸: 검출 영상마다 -
    double dwell_max = 5.0;                // 칸 점수 범위 ±
  } head;
  struct Drive {
    double stall_s = 20.0;               // 이만큼 stall_move_m 도 못 움직이면 그만
    double stall_move_m = 0.05;
    double spin_limit_deg = 360.0;       // spin_radius_m 안에서 이만큼 넘게 돌면 그 목표는 그만
    double spin_radius_m = 0.30;
    double stuck_backoff_m = 0.12;       // 갇혔을 때 물러나기
    int stuck_retries = 2;
    double low_obstacle_backoff_m = 0.20;
    double wall_backoff_m = 0.12;
    double cell_edge_margin_m = 0.08;    // cell 가장자리 이 안이면 벽
    double near_goal_m = 0.35;
    double aim_self_m = 0.5;  // 집으러 가는 대상 (aim) 둘레 이 안의 마커는 몸 앞을 막은 것으로 안 본다
    double corridor_halfwidth_m = 0.15;  // 몸 앞 통로 반폭
    double stop_x_m = 0.33;              // 이보다 가까이 막으면 세우고 치운다
  } drive;
  struct Clear {
    double sweep_x_m = 0.17;
    double push_spot_m = 0.15;
    int max_same_spot = 3;
    double box_height_m = 0.205;
    double look_standoff_m = 0.25;  // 쓸기 직전 depth 로 잴 때 손끝을 물체에서 이만큼 (카메라가 물체 전체를 보게)
    double look_pitch_deg = 60.0;   // 그때 내려다보는 각
    double skill_range_m = 0.6;     // 치우기 스킬 단독: 몸 앞 이 안의 막은 것을 치운다
  } clear;
  struct Approach {
    double standoff_m = 0.40;            // 물체 가운데에서 설 거리
    std::vector<double> turns_rad{0.0, 0.35, -0.35, 0.0};  // 못 집을 때마다 다가가는 방향
    double jitter_rad = 0.15;
    double arrived_m = 0.12;             // 설 자리가 이만큼 가까우면 안 간다
    bool direct_if_in_eye = false;       // 지금 눈에 보이면 설 자리로 돌지 않고 바로 lock on
    double in_eye_match_m = 0.25;
    bool close_backup = true;            // 몸 가까이 것은 cell 경로 없이 바로 lock on 으로 천천히 붙는다
    double close_margin_m = 0.20;        // standoff + 이 안이면 가깝다
  } approach;
  struct Lockon {
    double deadline_s = 12.0;
    bool far_extend = true;              // 멀리서 보며 다가가는 동안은 시간을 쓰지 않는다
    double far_gap_m = 0.20;
    double deadline_max_s = 40.0;
    double track_px = 200.0;             // lock 뒤 직전 화면 자리 (0~1000) 에서 이 안의 상자를 같은 물체로 본다
    double lost_stare_s = 0.6;           // 놓치면 서서 본다
    double lost_marker_check_s = 1.5;    // 마커가 지워졌으면 그만
    double lost_give_up_s = 6.0;
    double lost_backoff_s = 0.8;         // 가까이서 놓치면 물러난다
    double marker_refresh_m = 0.40;
    double pick_x_m = 0.22;              // 물체 가운데가 이 거리 (base_link) 면 집는다 — 터틀봇 몸 앞 끝 (0.069) 에서 15 cm (사용자 2026-12-09)
    double arrive_y_m = 0.03, arrive_gap_m = 0.03, blocked_gap_m = 0.12;
    double stuck_s = 3.0, stuck_move_m = 0.02, stuck_backoff_m = 0.10;
    double near_vote_m = 0.20;          // 집는 자리 이 안에서 본 종류를 센다
    int vote_min = 2;                   // 이만큼 보면 그 종류로
    double tilt_gain = 0.4, tilt_bias_limit = 0.35;
    int acquire_frames = 1;             // 이만큼 잇달아 눈으로 보면 lock (한 번 보이면 바로)
    int release_frames = 5;             // lock 뒤 이만큼 잇달아 못 보면 lock 풀림
    double aim_tol_px = 30.0;            // 선 뒤 화면 (1000 기준) 에서 물체와 그리퍼 사이 자리 차이가 이 안이어야 집는다
    double servo_range_m = 0.15;         // 설 자리 + 이 안이면 화면 서보 (고개 고정 · 몸으로 그리퍼 사이에 넣는다)
    double servo_vx_gain = 0.3;          // 집는 자리까지 거리 차이 (m) → 앞뒤 m/s
    double servo_wz_gain = 0.5;          // 화면 차이 (rad) → 매니퓰레이터 (joint1 · joint4) 한 장 보정 비율
    bool aim_gripper = true;            // 물체를 화면 가운데 대신 그리퍼 끝 자리 (손가락 사이) 에 맞춘다
    double lower_far_m = 0.5;           // 이보다 가까워지면 팔을 낮춰 손목 카메라를 내린다 (0 = 끔)
    double lower_j2 = -0.5, lower_j3 = -0.3;  // 집는 자리에서 다 내린 팔 (joint2 · 3)
    double vla_handoff_m = 0.0;         // 본 물체가 이 안에서 화면 밖으로 빠지면 VLA 집기로 넘긴다 (0 = 끔)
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
    int hold_points_min = 25;            // 쥠 판단 깊이: 손끝 둘레 5 cm 의 깊이 점이 이만큼 이상 (object_detector/held — 형태 감지가 켜져 있을 때)
    double grip_open = 0.0175, grip_closed = -0.010;  // 열림 17.5 mm 가 끝 (사용자 2026-12-11) — 19 mm 는 끝에 걸려 전류 0.3~0.4 A 로 버티다 과부하 (err 32) · 46 °C
    double arm_fast = 3.0, arm_sweep = 2.0;
    double scan_speed = 0.7;        // 행동 걸음 speed "scan" (형태 스캔 한 바퀴) — 느릴수록 YOLO 가 형태 마커와 많이 겹친다 (require_yolo)
    double unfold_wrist_rad = 0.6;  // 접힌 주행 자세 (joint2 < -1.7) 에서 다른 자세로 갈 때 먼저 joint4 만 이 각까지 든다 (작을수록 위). 0.0 이면 접힌 채 손목을 들다 걸려 과부하 — 주행 자세 (0.64) 면 안 든다
    double lying_height_m = 0.08, lying_elongation = 1.6;
    double max_top_m = 0.13, max_top_pet_m = 0.19;  // 이보다 높으면 벽이 섞였다
    bool wall_scrape = true;
    double wall_gap_m = 0.12, scrape_pull_m = 0.12;
    bool lying_realign = true;           // 누운 것은 긴 축 끝으로 다시 붙는다
    int realign_max = 3;
    std::string realign_mode = "move";   // move = 몸을 긴 축 끝으로 옮겨 다시 붙는다 (사용자 2026-12-11: 밀면 캔이 굴러간다) · push = 팔로 먼 끝을 밀어 세로로
    double realign_off_rad = 0.35;
    double align_len_m = 0.12, align_over_rad = 0.09, align_wrist_deg = 45.0;
    double angle_confidence_min = 0.5;
    double standing_top_m = 0.08, standing_grip_below_m = 0.04, standing_max_z_m = 0.12;
    double lie_z_min_m = 0.008, lie_z_max_m = 0.03;
    double pre_grasp_m = 0.08;
    double wrist_standing_deg = 88.0, wrist_lying_deg = 60.0;
    double finger_stuck_m = 0.010;
    std::vector<double> side_steps_m{0.0, 0.015, -0.015, 0.03, -0.03};
    double floor_check_s = 3.0, floor_match_m = 0.12;  // 집은 자리 둘레 이 안의 트랙 (트랙 자리는 본 자리 평균)
    struct Align {
      bool enabled = true;               // 그리퍼 사이 시야로 맞춘다
      int max_iters = 6;
      double accept_px = 30.0, reject_px = 250.0, category_bonus_px = 80.0;
      double step_m = 0.03, total_m = 0.06, gain = 0.7;
    } align;
    struct Vla {
      bool enabled = false;              // 집기를 VLA (action vla_pick → pa200 SmolVLA 서버) 로
      std::string url = "http://pa200.local:8766/act";
      int execute_steps = 2;             // 행동 묶음 (50 칸) 에서 이만큼 쓰고 다시 묻는다 — 5 는 늦게 다시 봐 내려가서 안 닫고 올라가 허공에서 닫았다 (실기 2026-12-11)
      double hz = 10.0;                  // 행동 주기 (학습 데이터 10 Hz)
      double timeout_s = 40.0;
      bool fallback = true;              // VLA 로 못 집으면 스크립트 집기 (lock on 부터)
      double start_m = 0.15;             // lock on 이 이 거리 (물체 가운데, base_link) 에 서서 VLA 에 넘긴다 (0 = lockon.pick_x_m) — pick 학습은 어깨에서 0.10~0.50 m, 실기 0.22 는 멀었다 (사용자 2026-12-11)
      int attempts = 3;                  // VLA 로 이만큼 해 보고 못 쥐면 스크립트 집기 (fallback) (사용자 2026-12-11)
    } vla;
    struct Planner {                     // 스크립트 집기 전에 쥘 곳을 누구에게 묻나 (사용자 2026-12-11)
      std::string mode = "script";       // script = lock on 이 잰 그대로 · claude = 손목 영상을 Claude 서버에 보내 물체 상자 · 선/누움을 받는다
      std::string url = "http://10.42.0.31:8769/opencode-go/vla";  // tools/cloude/cloude_ai_server.py (PC) — 기본 opencode (Muse Spark 1.3)
      double timeout_s = 300.0;  // AI 답을 기다린다 — 추론 모델은 1분 넘게 생각한다 (사용자 2026-12-11: "30초 안에 못 와도 기다려야지")
      double max_turn_deg = 15.0;        // AI 가 준 몸 돌기 · 앞으로 가 이보다 크면 AI 관절을 안 쓴다 (lock on 이 이미 세웠다 — 미세 조정만)
      double max_forward_m = 0.06;
    } planner;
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
  f("search.known_first_m", p.search.known_first_m);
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
  f("track.acquire_px", p.track.acquire_px);
  f("track.servo_gain", p.track.servo_gain);
  f("track.max_joint_speed", p.track.max_joint_speed);
  f("track.smooth", p.track.smooth);
  f("track.match_m", p.track.match_m);
  f("track.near_px", p.track.near_px);
  f("track.hold_s", p.track.hold_s);
  f("track.move_m", p.track.move_m);
  f("track.standoff_m", p.track.standoff_m);
  f("track.pitch_deg", p.track.pitch_deg);
  f("track.speed", p.track.speed);
  f("track.servo", p.track.servo);
  f("track.window_s", p.track.window_s);
  f("drive_track.deadband_deg", p.drive_track.deadband_deg);
  f("drive_track.smooth", p.drive_track.smooth);
  f("drive_track.max_joint_speed", p.drive_track.max_joint_speed);
  f("drive_track.center_after_s", p.drive_track.center_after_s);
  f("drive_track.center_speed", p.drive_track.center_speed);
  f("head.pan_limit_rad", p.head.pan_limit_rad);
  f("head.tilt_table", p.head.tilt_table);
  f("head.tilt_min", p.head.tilt_min);
  f("head.tilt_max", p.head.tilt_max);
  f("head.aim_marker_while_driving", p.head.aim_marker_while_driving);
  f("head.aim_range_m", p.head.aim_range_m);
  f("head.search_tilt_sweep", p.head.search_tilt_sweep);
  f("head.search_sweep_period_s", p.head.search_sweep_period_s);
  f("head.search_tilt_low", p.head.search_tilt_low);
  f("head.dwell_gain", p.head.dwell_gain);
  f("head.dwell_hit", p.head.dwell_hit);
  f("head.dwell_empty", p.head.dwell_empty);
  f("head.dwell_max", p.head.dwell_max);
  f("head.search_tilt_high", p.head.search_tilt_high);
  f("drive.stall_s", p.drive.stall_s);
  f("drive.stall_move_m", p.drive.stall_move_m);
  f("drive.spin_limit_deg", p.drive.spin_limit_deg);
  f("drive.spin_radius_m", p.drive.spin_radius_m);
  f("drive.stuck_backoff_m", p.drive.stuck_backoff_m);
  f("drive.stuck_retries", p.drive.stuck_retries);
  f("drive.low_obstacle_backoff_m", p.drive.low_obstacle_backoff_m);
  f("drive.wall_backoff_m", p.drive.wall_backoff_m);
  f("drive.cell_edge_margin_m", p.drive.cell_edge_margin_m);
  f("drive.near_goal_m", p.drive.near_goal_m);
  f("drive.aim_self_m", p.drive.aim_self_m);
  f("drive.corridor_halfwidth_m", p.drive.corridor_halfwidth_m);
  f("drive.stop_x_m", p.drive.stop_x_m);
  f("clear.sweep_x_m", p.clear.sweep_x_m);
  f("clear.push_spot_m", p.clear.push_spot_m);
  f("clear.max_same_spot", p.clear.max_same_spot);
  f("clear.box_height_m", p.clear.box_height_m);
  f("clear.look_standoff_m", p.clear.look_standoff_m);
  f("clear.look_pitch_deg", p.clear.look_pitch_deg);
  f("clear.skill_range_m", p.clear.skill_range_m);
  f("approach.standoff_m", p.approach.standoff_m);
  f("approach.turns_rad", p.approach.turns_rad);
  f("approach.jitter_rad", p.approach.jitter_rad);
  f("approach.arrived_m", p.approach.arrived_m);
  f("approach.direct_if_in_eye", p.approach.direct_if_in_eye);
  f("approach.in_eye_match_m", p.approach.in_eye_match_m);
  f("approach.close_backup", p.approach.close_backup);
  f("approach.close_margin_m", p.approach.close_margin_m);
  f("lockon.deadline_s", p.lockon.deadline_s);
  f("lockon.far_extend", p.lockon.far_extend);
  f("lockon.far_gap_m", p.lockon.far_gap_m);
  f("lockon.deadline_max_s", p.lockon.deadline_max_s);
  f("lockon.track_px", p.lockon.track_px);
  f("lockon.lost_stare_s", p.lockon.lost_stare_s);
  f("lockon.lost_marker_check_s", p.lockon.lost_marker_check_s);
  f("lockon.lost_give_up_s", p.lockon.lost_give_up_s);
  f("lockon.lost_backoff_s", p.lockon.lost_backoff_s);
  f("lockon.marker_refresh_m", p.lockon.marker_refresh_m);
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
  f("lockon.acquire_frames", p.lockon.acquire_frames);
  f("lockon.release_frames", p.lockon.release_frames);
  f("lockon.aim_gripper", p.lockon.aim_gripper);
  f("lockon.aim_tol_px", p.lockon.aim_tol_px);
  f("lockon.servo_range_m", p.lockon.servo_range_m);
  f("lockon.servo_vx_gain", p.lockon.servo_vx_gain);
  f("lockon.servo_wz_gain", p.lockon.servo_wz_gain);
  f("lockon.lower_far_m", p.lockon.lower_far_m);
  f("lockon.lower_j2", p.lockon.lower_j2);
  f("lockon.lower_j3", p.lockon.lower_j3);
  f("lockon.vla_handoff_m", p.lockon.vla_handoff_m);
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
  f("pick.hold_points_min", p.pick.hold_points_min);
  f("pick.grip_open", p.pick.grip_open);
  f("pick.grip_closed", p.pick.grip_closed);
  f("pick.arm_fast", p.pick.arm_fast);
  f("pick.arm_sweep", p.pick.arm_sweep);
  f("pick.unfold_wrist_rad", p.pick.unfold_wrist_rad);
  f("pick.scan_speed", p.pick.scan_speed);
  f("pick.lying_height_m", p.pick.lying_height_m);
  f("pick.lying_elongation", p.pick.lying_elongation);
  f("pick.max_top_m", p.pick.max_top_m);
  f("pick.max_top_pet_m", p.pick.max_top_pet_m);
  f("pick.wall_scrape", p.pick.wall_scrape);
  f("pick.wall_gap_m", p.pick.wall_gap_m);
  f("pick.scrape_pull_m", p.pick.scrape_pull_m);
  f("pick.lying_realign", p.pick.lying_realign);
  f("pick.realign_max", p.pick.realign_max);
  f("pick.realign_mode", p.pick.realign_mode);
  f("pick.realign_off_rad", p.pick.realign_off_rad);
  f("pick.align_len_m", p.pick.align_len_m);
  f("pick.align_over_rad", p.pick.align_over_rad);
  f("pick.align_wrist_deg", p.pick.align_wrist_deg);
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
  f("pick.vla.start_m", p.pick.vla.start_m);
  f("pick.vla.attempts", p.pick.vla.attempts);
  f("pick.planner.mode", p.pick.planner.mode);
  f("pick.planner.url", p.pick.planner.url);
  f("pick.planner.timeout_s", p.pick.planner.timeout_s);
  f("pick.planner.max_turn_deg", p.pick.planner.max_turn_deg);
  f("pick.planner.max_forward_m", p.pick.planner.max_forward_m);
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
