// 분리수거 (사용자 2026-12-13 — 플랜을 처음부터 다시): 스킬을 이어 붙인다. 종류 (캔 · 페트 · 종이) 마다 하나씩 회수통에 넣으면 끝.
//   셀마다 (지금 셀 → 가까운 셀 차례, 셀 사이는 nav_cell): 형태 마커 (shape_*) 중 가까운 것으로 바로 —
//     다가가기 (긴 축이 어긋나면 팔로 밀고 · 휘저어 정렬하고 다시) → 종류 확인 (10 번 투표) → 집기 → 넣기. 후보가 없으면 팔로 둘러보다 하나가 생기면 거기서 멈추고 간다
//   (전체를 다 스캔하고 가지 않는다). 상자 (box) · 이미 넣은 종류 · 종류를 못 정한 것은 건너뛴다. 못 집은 것은 다섯 번까지 (집기 성공이 한 번에 35~40 %).
//   한 바퀴 다 둘러봐도 더 없으면 다음 셀
#include <algorithm>
#include <cmath>
#include <map>
#include <set>

#include "nodes/mission/mission_manager.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

MissionManager::SkillEnd MissionManager::skill_recycle(Handle& handle, int generation, srf::Json& result) {
  std::set<std::string> wanted{"can", "pet", "paper"};
  std::vector<srf::msgs::Point> skip;  // 건너뛸 물체 자리 (map) — 상자 · 종류 모름 · 두 번 실패
  std::map<std::string, int> tries;    // 마커 이름 → 실패한 횟수
  auto placed = srf::Json::array();
  const auto here = [&] {
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    return srf::msgs::Point{t.x, t.y, 0.0};
  };
  const auto stop = [&](const std::string& why) { return SkillEnd{alive(handle, generation) ? "failed" : "stopped", why}; };
  // 스킬 하나 실행 + 로그 한 줄: 끝 상태를 돌려준다
  srf::Json out = srf::Json::object();  // 마지막 스킬의 결과 (종류 확인의 class …)
  const auto step = [&](const char* what, const std::string& target, auto fn) {
    out = srf::Json::object();
    const SkillEnd e = fn(out);
    logger().info("MissionManager: [분리수거] %s %s → %s: %s", what, target.c_str(), e.state.c_str(), e.detail.c_str());
    return e;
  };
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  std::vector<srf::msgs::MapZone> cells;
  for (const auto& z : markers.zones)
    if (z.kind == "cell") cells.push_back(z);
  if (cells.empty()) return {"failed", "셀 구역이 없다 — 미션-마커 [cell]"};
  shape_watch(true);
  struct Off {
    MissionManager& self;
    ~Off() { self.shape_watch(false); }
  } off{*this};
  beep("mission_start");
  std::string ignore;
  (void)arm_pose(handle, generation, {}, "cruise", ignore);
  for (std::set<std::string> visited; visited.size() < cells.size() && !wanted.empty();) {
    // 다음 셀: 지금 있는 셀 → 안 간 셀 중 가까운 것
    const auto me = here();
    const auto cost = [&](const srf::msgs::MapZone& z) {
      return visited.count(z.name) ? 1e9 : std::hypot(z.pose.position.x - me.x, z.pose.position.y - me.y) - (srf::nodes::zone_contains(z, me.x, me.y) ? 100.0 : 0.0);
    };
    const auto cell = *std::min_element(cells.begin(), cells.end(), [&](const auto& a, const auto& b) { return cost(a) < cost(b); });
    visited.insert(cell.name);
    const srf::msgs::Pose2D center{cell.pose.position.x, cell.pose.position.y, 0.0};
    set_phase("셀 이동", cell.name);
    if (!srf::nodes::zone_contains(cell, me.x, me.y)) {
      std::string error;
      (void)arm_pose(handle, generation, {}, "cruise", error);  // 셀 사이를 갈 때만 접는다 (집는 동안은 편 채로)
      error.clear();
      if (drive(handle, generation, {center}, false, error) != Drive::Arrived) {
        if (!alive(handle, generation)) return stop("중지");
        logger().warn("MissionManager: [분리수거] %s 로 못 갔다 (%s) → 다음 셀", cell.name.c_str(), error.c_str());
        continue;
      }
    }
    // 가까운 후보 (형태 마커) 하나. 짧은 쪽이 15 cm 넘는 것은 물품이 아니라 (골판지 상자 20×30) 그 자리에서 건너뛴다
    const auto next = [&]() -> std::optional<Shape> {
      const auto pos = here();
      std::optional<Shape> best;
      for (const auto& s : shapes()) {
        const auto skipped = [&] { return std::any_of(skip.begin(), skip.end(), [&](const auto& q) { return std::hypot(q.x - s.map.x, q.y - s.map.y) < 0.12; }); };
        if (skipped()) continue;  // 셀에 묶지 않는다 — 둘러보다 보인 것은 이웃 셀 것이어도 바로 간다 (셀 이동은 nav_cell)
        if (std::min(s.size.x, s.size.y) > 0.15) {
          logger().warn("MissionManager: [분리수거] %s 건너뛴다: 상자 크기 %.0f×%.0f cm", s.name.c_str(), s.size.x * 100, s.size.y * 100);
          skip.push_back(s.map);
          continue;
        }
        if (!best || std::hypot(s.map.x - pos.x, s.map.y - pos.y) < std::hypot(best->map.x - pos.x, best->map.y - pos.y)) best = s;
      }
      return best;
    };
    publish_status("running", "recycle", cell.name + " — 남은 종류 " + std::to_string(wanted.size()));
    while (!wanted.empty()) {  // 이 셀의 물체 하나씩 — 가까운 것부터. 없으면 후보가 하나 생길 때까지 둘러본다 (생기면 바로 간다)
      if (!alive(handle, generation)) return stop("중지");
      auto target = next();
      if (!target) {
        std::string error;
        const auto d = look_around(handle, generation, error, [&] { return next().has_value(); });
        logger().info("MissionManager: [분리수거] %s 둘러보기 → %s", cell.name.c_str(), d == Drive::Found ? "후보가 생겼다" : d == Drive::Stopped ? "중지" : "더 없다");
        if (d == Drive::Stopped) return stop("중지");
        if (d != Drive::Found || !(target = next())) break;
      }
      std::string name = target->name;
      const auto give_up = [&](const std::string& why) {
        logger().warn("MissionManager: [분리수거] %s 건너뛴다: %s", name.c_str(), why.c_str());
        skip.push_back(target->map);
      };
      if (std::min(target->size.x, target->size.y) > 0.15) {  // 짧은 쪽이 15 cm 넘는 것은 물품이 아니다 (골판지 상자 20×30)
        give_up("상자 크기");
        continue;
      }
      srf::Json args = srf::Json::object();
      args["target"] = name;
      // 이름이 사라졌으면 (가까이서 다시 재다 다른 마커와 합쳐지거나 새 번호로 다시 생겼다) 마지막 자리 15 cm 안의 형태 마커를 이어받는다
      const auto follow = [&] {
        if (const auto now_s = shape_of(name)) return target->map = now_s->map, true;
        std::optional<Shape> best;
        for (const auto& o : shapes())
          if (const double d = std::hypot(o.map.x - target->map.x, o.map.y - target->map.y); d < 0.15 && (!best || d < std::hypot(best->map.x - target->map.x, best->map.y - target->map.y))) best = o;
        if (!best) return false;
        logger().info("MissionManager: [분리수거] %s 가 없어졌다 → 같은 자리의 %s 를 이어받는다", name.c_str(), best->name.c_str());
        name = best->name, args["target"] = name, target->map = best->map;
        return true;
      };
      // 다가가기 → 누운 것의 긴 축이 8° 넘게 어긋났으면 (몸으로 못 맞췄다 · 벽 옆) 팔로 정렬하고 다시 다가간다 (2 번까지)
      bool near = false;
      for (int n = 0; n < 5; ++n) {
        if (step("다가가기", name, [&](srf::Json& r) { return skill_approach(handle, generation, args, r); }).state != "done") {
          // 정면에 못 섰지만 팔이 닿는 데 (옆 25 cm 안) 있으면 — 벽 옆이라 설 자리에 못 간 것: 팔로 꺼내 (끌어오기 · 밀기) 다시 다가간다
          if (!alive(handle, generation) || n == 4 || !out["side_cm"].is_number() || std::abs(out["side_cm"].as_double()) > 25.0) break;
          logger().info("MissionManager: [분리수거] %s 정면에 못 섰다 (옆 %.0f cm) → 팔로 꺼내고 다시 다가간다", name.c_str(), out["side_cm"].as_double());
          (void)follow();
          if (step("정렬", name, [&](srf::Json& r) { return skill_nudge(handle, generation, args, r); }).state == "stopped") return stop("중지");
          try {
            (void)call_service<srf::msgs::String, srf::msgs::String>("object_detector/shape_reset", srf::msgs::String{"{\"name\":\"" + name + "\"}"});
          } catch (const std::exception&) {
          }
          continue;
        }
        near = true;
        const double off = out["axis_off_deg"].as_double();
        if (!out["lying"].as_bool() || std::abs(off) <= 10.0 || n == 4) break;
        // 어긋났으면 방향을 바꾸기 전에 팔로 물체를 건드려 각도를 바꾼다: 첫 번 (n = 0) 은 밀어 맞추고 (nudge), 그다음부터는 번갈아 휘젓는다 (stir) — 정렬된 상태가 나올 때까지
        logger().info("MissionManager: [분리수거] %s 긴 축이 %.0f° 어긋났다 → 팔로 %s 다시 다가간다 (%d번째)", name.c_str(), off, n == 0 ? "밀어 맞추고" : "휘젓고", n + 1);
        (void)follow();
        srf::Json nudge_args = args;
        if (n > 0) nudge_args["mode"] = "stir", nudge_args["dir"] = n % 2 ? 1.0 : -1.0;
        if (step("정렬", name, [&](srf::Json& r) { return skill_nudge(handle, generation, nudge_args, r); }).state == "stopped") return stop("중지");
        // 건드려 움직였다 — 마커의 예전 점을 비우고 지금 깊이로 새로 잰다 (안 비우면 예전 자리와 섞여 5.7 cm 옆을 쥐었다)
        try {
          (void)call_service<srf::msgs::String, srf::msgs::String>("object_detector/shape_reset", srf::msgs::String{"{\"name\":\"" + name + "\"}"});
        } catch (const std::exception& e) {
          logger().warn("MissionManager: [분리수거] %s 새로 재기 실패: %s", name.c_str(), e.what());
        }
      }
      if (!near) {
        if (!alive(handle, generation)) return stop("중지");
        if (++tries[name] >= 2) give_up("두 번 못 갔다");
        continue;
      }
      (void)follow();
      args["x"] = target->map.x, args["y"] = target->map.y;  // 마커가 잠깐 없을 때 물을 자리
      if (step("종류 확인", name, [&](srf::Json& r) { return skill_classify(handle, generation, args, r); }).state != "done") {
        if (!alive(handle, generation)) return stop("중지");
        give_up("종류를 못 정했다");
        continue;
      }
      const std::string klass = out["class"].as_string();  // 마커에 반영되기 (다음 프레임) 전이라 스킬 결과를 쓴다
      if (!wanted.count(klass)) {
        give_up(klass == "box" ? "상자" : "이미 넣은 종류 " + klass);
        continue;
      }
      (void)follow();
      args["class"] = klass;  // 쥐는 높이가 종류마다 다르다 (누운 페트)
      if (step("줍기", name, [&](srf::Json& r) { return skill_pick(handle, generation, args, r); }).state != "done") {
        if (!alive(handle, generation)) return stop("중지");
        // 시뮬레이터의 스크립트 집기는 한 번에 35~40 % (벤치 120 회 — 힘 · 마찰 · 동작 값을 바꿔도 잡음 안) — 다시 다가가 5 번까지 (88 %)
        if (++tries[name] >= 5) give_up("다섯 번 못 집었다");
        continue;
      }
      // 쥔 채로는 다음 물체로 가지 않는다: 못 넣으면 다시 (2 번 더). 끝내 못 넣으면 그 자리 바닥에 내려놓고 나서 다음으로
      srf::Json place_args = srf::Json::object();
      place_args["category"] = klass;
      bool put = false, dropped = false;
      for (int t = 0; t < 3 && !put && !dropped; ++t) {
        if (t > 0) logger().warn("MissionManager: [분리수거] %s 넣기 %d 번째", klass.c_str(), t + 1);
        const auto e = step("넣기", klass, [&](srf::Json& r) { return skill_place(handle, generation, place_args, r); });
        if (!alive(handle, generation)) return stop("중지");
        put = e.state == "done";
        dropped = e.detail.find("떨어뜨렸다") != std::string::npos;  // 가다가 놓쳤다 — 바닥의 그것을 다시 찾는다
      }
      if (!put) {
        if (!dropped) {
          logger().warn("MissionManager: [분리수거] %s 를 세 번 못 넣었다 → 바닥에 내려놓는다", name.c_str());
          std::string why;
          double floor_z = 0.0;
          try {
            floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
          } catch (const std::exception&) {
          }
          (void)arm_to(handle, generation, {0.24, 0.0, floor_z + 0.05}, -1.0, pol_.pick.arm_fast, why);
          (void)release(handle, generation, why);
          give_up("못 넣었다 (바닥에 내려놓음)");
        }
        continue;
      }
      beep("mission_dropped");
      wanted.erase(klass);
      skip.push_back(target->map);
      placed.push(name + "=" + klass);
      logger().info("MissionManager: [분리수거] %s 를 %s 회수통에 넣었다 — 남은 종류 %zu", name.c_str(), klass.c_str(), wanted.size());
      if (!wanted.empty() && drive(handle, generation, {center}, false, ignore) != Drive::Arrived && !alive(handle, generation)) return stop("중지");  // 회수통에서 이 셀로 돌아온다
    }
  }
  std::string left;
  for (const auto& w : wanted) left += (left.empty() ? "" : " · ") + w;
  result["placed"] = placed;
  result["missing"] = left;
  if (const auto home = std::find_if(markers.markers.begin(), markers.markers.end(), [](const auto& m) { return m.name == "robot_home"; }); home != markers.markers.end()) {
    (void)drive(handle, generation, {{home->pose.position.x, home->pose.position.y, srf::tfmath::yaw_of(home->pose.orientation)}}, false, ignore);
    (void)arm_pose(handle, generation, {}, "stow", ignore);
  }
  if (!alive(handle, generation)) return stop("중지");
  return {"done", wanted.empty() ? "세 종류를 다 넣었다" : "다 돌았다 — 못 찾은 종류: " + left};
}

}  // namespace srf_recycling_ws
