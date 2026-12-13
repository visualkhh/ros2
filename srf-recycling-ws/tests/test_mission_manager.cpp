// mission: 분리수거 탭 명령 문장 → 명령 (분리수거해 · 중지하고 처음위치로)
#include "nodes/mission/mission_manager.hpp"
#include "test_framework.hpp"

#include <chrono>
#include <cstdio>
#include <limits>

#include "srf/tf/math.hpp"

SRF_TEST(mission_parse_command) {
  using srf_recycling_ws::parse_command;
  CHECK_EQ(std::string("recycle"), parse_command("분리수거해").value_or(""));
  CHECK_EQ(std::string("home"), parse_command("중지하고 처음위치로").value_or(""));
  CHECK_EQ(std::string("home"), parse_command("처음 위치로").value_or(""));
  CHECK_EQ(std::string("recycle"), parse_command("캔 분리수거해").value_or(""));  // 종류는 나누지 않는다
  CHECK_EQ(std::string("clear"), parse_command("치우기").value_or(""));
  CHECK_EQ(std::string("detect"), parse_command("감지").value_or(""));
  CHECK_EQ(std::string("shape_detect"), parse_command("형태 감지").value_or(""));
  CHECK_EQ(std::string("shape_scan"), parse_command("형태 스캔").value_or(""));
  CHECK_EQ(std::string("remember"), parse_command("여기 기억해").value_or(""));
  CHECK(!parse_command("안녕").has_value());
}

SRF_TEST(mission_search_route_and_seen) {
  using namespace srf_recycling_ws;
  srf::msgs::MapMarkers m;
  for (const char* name : {"search_10", "search_2", "search_1", "robot_home"}) {
    srf::msgs::MapMarker k;
    k.name = name;
    k.kind = std::string(name) == "robot_home" ? "home" : "search";
    k.pose.position.x = std::string(name) == "search_10" ? 10.0 : std::string(name) == "search_2" ? 2.0 : 1.0;
    k.pose.orientation.w = 1.0;
    m.markers.push_back(k);
  }
  const auto route = search_route(m);  // 번호 순 (10 은 2 뒤), 다른 마커는 뺀다
  CHECK_EQ(3u, route.size());
  CHECK_NEAR(1.0, route[0].x, 1e-9);
  CHECK_NEAR(2.0, route[1].x, 1e-9);
  CHECK_NEAR(10.0, route[2].x, 1e-9);
  CHECK(search_route(srf::msgs::MapMarkers{}).empty());
  // 찾을 물체: object_detector 마커 · 찾는 종류 · 한 번이라도 본 것 · 넘긴 것 아님 · 거리 안에서 가장 가까운 것
  srf::msgs::MapMarkers seen;
  const auto add = [&](const char* name, const char* category, double x, const char* times) {
    srf::msgs::MapMarker k;
    k.name = name;
    k.owner = "object_detector";
    k.pose.position.x = x;
    k.properties = {{"category", category}, {"seen", times}};
    seen.markers.push_back(k);
  };
  add("item_can_1", "can", 0.5, "3");
  add("item_pet_2", "pet", 0.3, "1");    // 한 번 본 것도 고른다 (헛것이면 lock on 에서 지워진다)
  add("box_3", "obstacle", 0.2, "5");    // 박스는 찾는 종류가 아니다
  add("item_paper_4", "paper", 0.9, "4");
  const std::set<std::string> all{"can", "pet", "paper"};
  CHECK_EQ(std::string("item_pet_2"), std::string(pick_target(seen, all, {}, 0.0, 0.0, 1.2)->name));
  const std::map<std::string, int> no_pet{{"item_pet_2", 1}};
  CHECK_EQ(std::string("item_can_1"), std::string(pick_target(seen, all, no_pet, 0.0, 0.0, 1.2)->name));
  CHECK_EQ(std::string("item_paper_4"), std::string(pick_target(seen, all, {{"item_pet_2", 1}, {"item_can_1", 1}}, 0.0, 0.0, 1.2)->name));  // 넘긴 것은 빼고 (넘길 때 1번 → 지금 3번: 5번 더 안 봤다)
  CHECK_EQ(std::string("item_can_1"), std::string(pick_target(seen, all, {{"item_pet_2", 1}, {"item_can_1", -2}}, 0.0, 0.0, 1.2)->name));  // 넘긴 뒤 5번 더 보였다 → 다시
  CHECK(pick_target(seen, all, {}, 0.0, 0.0, 0.25) == nullptr);  // 거리 밖
  CHECK(pick_target(seen, {"pet"}, no_pet, 0.0, 0.0, 1.2) == nullptr);
}

SRF_TEST(mission_front_point_and_object_at) {
  using namespace srf_recycling_ws;
  // 라이다 (base_link 와 같은 자리): 정면 0.25 m · 옆 (90°) 0.10 m · 비스듬히 통로 밖
  srf::msgs::LaserScan scan;
  scan.angle_min = 0.0;
  scan.angle_increment = 3.14159265358979323846 / 4.0;  // 0° · 45° · 90°
  scan.range_min = 0.05;
  scan.ranges = {0.25f, 0.40f, 0.10f};
  const auto f = front_point(scan, srf::msgs::Transform{}, 0.15);
  CHECK(f.has_value());
  CHECK_NEAR(0.25, f->x, 1e-6);  // 45° 점 (y 0.28) · 90° 점 (x 0) 은 통로 밖
  scan.ranges = {std::numeric_limits<float>::infinity(), 0.40f, 0.10f};
  CHECK(!front_point(scan, srf::msgs::Transform{}, 0.15).has_value());
  // 검출 마커 (owner=object_detector) 만, 회수통은 빼고, 반경 (radius) + 여유 안
  srf::msgs::MapMarkers m;
  const auto add = [&](const char* name, const char* owner, const char* category, double x, const char* radius) {
    srf::msgs::MapMarker k;
    k.name = name;
    k.owner = owner;
    k.pose.position.x = x;
    k.properties = {{"category", category}, {"radius", radius}};
    m.markers.push_back(k);
  };
  add("item_pet_3", "object_detector", "pet", 1.0, "0.10");
  add("box_0", "object_detector", "obstacle", 2.0, "0.25");
  add("bin_30", "object_detector", "bin", 3.0, "0.25");
  add("cell_1", "", "", 1.0, "0.50");
  const auto* pet = object_at(m, 1.12, 0.0, 0.05);
  CHECK(pet != nullptr && pet->name == "item_pet_3");
  CHECK(object_at(m, 1.2, 0.0, 0.05) == nullptr);
  CHECK(object_at(m, 2.25, 0.0, 0.05) != nullptr);
  CHECK(object_at(m, 3.0, 0.0, 0.05) == nullptr);  // 회수통은 치우지 않는다
}

SRF_TEST(mission_front_extent) {
  using namespace srf_recycling_ws;
  // 0.25 m 앞에 y -0.05 ~ 0.20 박스 (1 cm 간격 점) · 그 옆 y 0.30 에 다른 것 (4 cm 넘게 떨어짐)
  srf::msgs::LaserScan scan;
  scan.range_min = 0.05;
  scan.angle_increment = 0.0;
  std::vector<double> angles;
  for (double y = -0.05; y <= 0.2001; y += 0.01) angles.push_back(std::atan2(y, 0.25));
  angles.push_back(std::atan2(0.30, 0.25));
  // 각마다 따로 넣으려고 점 하나짜리 스캔을 이어 붙이지 않고, 고르게 나눈 각에 가장 가까운 거리만 채운다
  scan.angle_min = -1.0;
  scan.angle_increment = 0.001;
  scan.ranges.assign(2001, std::numeric_limits<float>::infinity());
  for (const double a : angles) {
    const double y = 0.25 * std::tan(a);
    scan.ranges[static_cast<std::size_t>(std::lround((a + 1.0) / 0.001))] = static_cast<float>(std::hypot(0.25, y));
  }
  const auto e = front_extent(scan, srf::msgs::Transform{}, srf::msgs::Point{0.25, 0.0, 0.0});
  CHECK(e.has_value());
  CHECK_NEAR(-0.05, e->first, 0.002);
  CHECK_NEAR(0.20, e->second, 0.002);  // y 0.30 은 다른 물체
  CHECK(!front_extent(scan, srf::msgs::Transform{}, srf::msgs::Point{0.25, -0.3, 0.0}).has_value());
}

SRF_TEST(mission_aim_joints_gripper_faces_object) {
  using namespace srf_recycling_ws;
  const srf::msgs::Point cam{0.048, 0.0325, 0.0636};  // URDF link5 → camera_color_optical_frame
  for (const auto& at : {srf::msgs::Point{0.25, 0.05, 0.03}, srf::msgs::Point{0.85, -0.05, 0.08}}) {  // 몸 앞 (joint1 = 0 쪽) 가까이 · 멀리
    const auto q = aim_joints(at, cam, -0.01, 0.12, 60.0);
    CHECK(q.has_value());
    const auto t = arm_camera_tcp(*q, cam, -0.01)[1];
    const auto w = arm_camera_tcp(*q, srf::msgs::Point{0.0, 0.0, 0.0}, -0.01)[0];
    const auto angle = [](const srf::msgs::Point& a, const srf::msgs::Point& b, const srf::msgs::Point& c) {  // a→b 와 a→c 사이
      const double ax = b.x - a.x, ay = b.y - a.y, az = b.z - a.z, bx = c.x - a.x, by = c.y - a.y, bz = c.z - a.z;
      return std::acos((ax * bx + ay * by + az * bz) / std::sqrt((ax * ax + ay * ay + az * az) * (bx * bx + by * by + bz * bz)));
    };
    if (std::hypot(at.x + 0.08, at.y) < 0.5) {  // 가깝다: 손목 → 손끝 → 물체가 한 줄 (1° 안), 손끝이 물체에서 떨어져 있다
      CHECK(angle(w, t, at) < 0.02);
      CHECK(std::hypot(at.x - t.x, at.y - t.y, at.z - t.z) > 0.09);
    } else {  // 멀다: 카메라 광축 (그리퍼보다 30° 숙임) 이 물체로
      const auto c = arm_camera_tcp(*q, cam, -0.01)[0];
      const auto look = arm_camera_tcp(*q, srf::msgs::Point{cam.x + std::cos(0.5235987756), cam.y, cam.z - std::sin(0.5235987756)}, -0.01)[0];
      CHECK(angle(c, look, at) < 0.02);
    }
  }
  // joint1 = 0 은 몸 앞: 바로 앞 물체는 joint1 ~0, 바로 뒤 (뒤 ±18° 는 joint1 한계 밖) 는 그리퍼로 못 바라본다
  const auto front = aim_joints(srf::msgs::Point{0.24, 0.0, 0.03}, cam, -0.01, 0.12, 60.0);
  CHECK(front.has_value() && std::abs((*front)[0]) < 0.05);
  CHECK(!aim_joints(srf::msgs::Point{-0.46, 0.0, 0.03}, cam, -0.01, 0.12, 60.0).has_value());
}

SRF_TEST(mission_parse_seen) {
  using namespace srf_recycling_ws;
  const auto json = srf::Json::parse(R"({"camera":"realsense","objects":[{"category":"can","bbox":[100,200,300,400],"base":[0.3,0.05,0.03]},{"category":"obstacle","bbox":[0,0,10,10]}]})");
  CHECK(json.has_value());
  const auto seen = parse_seen(*json);
  CHECK_EQ(1u, seen.size());  // 3D 없는 박스는 뺀다
  CHECK_EQ(std::string("can"), seen[0].category);
  CHECK_NEAR(0.05, seen[0].base.y, 1e-9);
  CHECK_NEAR(300.0, seen[0].cy, 1e-9);
}


// 화면 서보: 물체를 + 시선 위 · 카메라에서 0.30 m 로 끌어오고 (가까운 것), 닿지 않는 먼 것 (0.9 m) 은 거리 대신 + 에 두기를 지킨다 · 걸음이 가볍다
SRF_TEST(mission_visual_servo_step) {
  using namespace srf_recycling_ws;
  constexpr double kPi = 3.14159265358979323846;
  srf::msgs::Transform cam;  // link5 → camera_color_optical_frame (URDF 대략: 앞 4 cm · 위 7 cm, 30° 숙임)
  cam.translation = {0.043, 0.0175, 0.071};
  cam.rotation = srf::tfmath::multiply(srf::tfmath::from_rpy(0.0, kPi / 6.0, 0.0), srf::tfmath::from_rpy(-kPi / 2.0, 0.0, -kPi / 2.0));
  const std::array<double, 2> ray{0.05, 0.25};  // + 는 화면 가운데보다 조금 오른쪽 아래
  const double floor_z = -0.01;
  for (const auto& obj : {srf::msgs::Point{0.40, 0.10, 0.03}, srf::msgs::Point{0.30, -0.25, 0.03}, srf::msgs::Point{0.90, 0.05, 0.03}}) {
    std::array<double, 4> q{0.0, -1.0, 0.3, 0.7};  // cruise
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < 200; ++k) q = visual_servo_step(q, cam, obj, ray, 0.30, kPi / 3.0, floor_z, 0.7, 0.05);
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / 200.0;
    const auto e = servo_error(q, cam, obj, ray, floor_z);
    std::printf("  servo (%.2f, %.2f): 각 오차 %.4f, %.4f rad · 카메라 %.3f m · 팔 %.2f %.2f %.2f %.2f · 걸음 %.1f us\n", obj.x, obj.y, e[0], e[1], e[2], q[0], q[1], q[2], q[3], us);
    CHECK(std::abs(e[0]) < 0.02 && std::abs(e[1]) < 0.02);  // + 에서 1° 안 (~15 px)
    if (obj.x < 0.5) CHECK(std::abs(e[2] - 0.30) < 0.03);
    CHECK(us < 500.0);  // Pi (~8 배 느림) 에서도 틱 (50 ms) 의 몇 %
  }
  // 움직이는 물체 (몸이 0.5 rad/s 로 도는 것과 같다): 20 Hz 로 따라가며 + 에서 6° 안
  std::array<double, 4> q{0.0, -1.0, 0.3, 0.7};
  double worst = 0.0;
  for (int k = 0; k < 100; ++k) {
    const double a = 0.025 * k;  // 0.5 rad/s · 50 ms — 2.5 rad 까지 (joint1 한계 2.82 안)
    const srf::msgs::Point obj{-0.08 + 0.45 * std::cos(a), 0.45 * std::sin(a), 0.03};
    q = visual_servo_step(q, cam, obj, ray, 0.30, kPi / 3.0, floor_z, 0.7, 0.05);
    if (k > 40) worst = std::max(worst, std::abs(servo_error(q, cam, obj, ray, floor_z)[0]));
  }
  std::printf("  servo 0.5 rad/s 따라가기: 가로 각 오차 최대 %.3f rad\n", worst);
  CHECK(worst < 0.10);  // ~6° (+ 250 px 는 ~17°)
}

// 주행 트래킹: joint1_aim 은 주행 자세 joint2~4 그대로 joint1 만으로 물체를 + 가로에 · joint1_follow 는 데드밴드 · 저역 통과 · 속도 제한
SRF_TEST(mission_align_push_arc) {
  using namespace srf_recycling_ws;
  constexpr double kArmX = 0.08, kOff = 0.35, kOver = 0.09;
  // 팔 방향 (몸 앞) 과 나란히 누움 → 밀지 않는다
  CHECK(!align_push_arc(0.22, 0.0, 0.0, 0.12, kArmX, kOff, kOver).has_value());
  CHECK(!align_push_arc(0.22, 0.0, 3.1, 0.12, kArmX, kOff, kOver).has_value());  // 긴 축은 π 주기
  // 가로로 누움 (90°): 먼 끝 = 왼쪽 (+y) 끝 · 바깥에서 물체 방향 (0) 쪽으로 민다
  const auto a = align_push_arc(0.22, 0.0, 1.57, 0.12, kArmX, kOff, kOver);
  CHECK(a.has_value());
  CHECK((*a)[1] > (*a)[2]);                          // 시작 각 > 끝 각 (왼쪽에서 오른쪽으로)
  CHECK_NEAR(0.0, (*a)[2], 1e-9);                   // 끝 = 물체 방향
  CHECK_NEAR(std::hypot(0.30, 0.06), (*a)[0], 1e-3);  // 반지름 = 먼 끝 (joint1 축에서)
  // 반대로 비틀어진 것 (-60°): 먼 끝은 오른쪽 → 오른쪽 바깥에서 왼쪽으로
  const auto b = align_push_arc(0.22, 0.0, -1.05, 0.12, kArmX, kOff, kOver);
  CHECK(b.has_value());
  CHECK((*b)[1] < (*b)[2]);
}

SRF_TEST(mission_drive_track_joint1) {
  using namespace srf_recycling_ws;
  constexpr double kPi = 3.14159265358979323846;
  srf::msgs::Transform cam;  // mission_visual_servo_step 과 같은 카메라
  cam.translation = {0.043, 0.0175, 0.071};
  cam.rotation = srf::tfmath::multiply(srf::tfmath::from_rpy(0.0, kPi / 6.0, 0.0), srf::tfmath::from_rpy(-kPi / 2.0, 0.0, -kPi / 2.0));
  const std::array<double, 2> ray{0.05, 0.25};
  for (const auto& obj : {srf::msgs::Point{0.6, 0.3, 0.03}, srf::msgs::Point{0.5, -0.4, 0.03}}) {
    std::array<double, 4> q{-0.0522, -2.0693, 1.5278, 0.6381};  // cruise (manipulator.json)
    for (int k = 0; k < 5; ++k) q[0] = joint1_aim(q, cam, obj, ray, -0.01);
    CHECK(std::abs(servo_error(q, cam, obj, ray, -0.01)[0]) < 0.01);  // 가로 0.6° 안
    CHECK_NEAR(-2.0693, q[1], 1e-12);                                // joint2~4 는 그대로
  }
  const double db = 2.0 * kPi / 180.0;
  auto r = joint1_follow(0.0, 0.0, 0.03, db, 1.0, 0.025);  // 데드밴드 안: 그 자리
  CHECK_NEAR(0.0, r[0], 1e-12);
  r = joint1_follow(0.0, 0.0, 1.0, db, 1.0, 0.025);  // 멀다: 한 틱 max_step 까지
  CHECK_NEAR(0.025, r[0], 1e-12);
  r = joint1_follow(0.0, 0.0, 1.0, 0.0, 0.25, 10.0);  // 저역 통과: 목표는 smooth 만큼만
  CHECK_NEAR(0.25, r[1], 1e-12);
  // 물체가 0.1 rad/s 로 돌고 검출이 틱마다 ±0.08 rad 튄다: joint1 은 거꾸로 가지 않고 따라간다
  double q = 0.0, aim = 0.0;
  int reversals = 0;
  for (int k = 0; k < 200; ++k) {
    r = joint1_follow(q, aim, 0.005 * k + (k % 2 ? 0.08 : -0.08), db, 0.25, 0.025);
    if (r[0] < q - 1e-9) ++reversals;
    q = r[0], aim = r[1];
  }
  std::printf("  주행 트래킹 joint1: 끝 %.3f (물체 %.3f) · 거꾸로 %d\n", q, 0.005 * 199, reversals);
  CHECK_EQ(0, reversals);
  CHECK(std::abs(q - 0.995) < 0.1);
}
