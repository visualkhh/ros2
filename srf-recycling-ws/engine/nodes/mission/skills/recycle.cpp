// 분리수거 (사용자 2026-12-13 — 버튼으로 하나씩 확인한 스킬을 잇는다). 종류 (캔 · 페트 · 종이) 마다 하나씩 회수통에 넣으면 끝.
//   스캔 자리마다 (지금 자리 → 3D 마커가 없으면 search_11 → search_12 → search_13, 사이는 nav_cell):
//     1) 오브젝트 형태 스캔 → 2) 형태 마커 중 가장 가까운 것: 3D 마커 중 가까운 곳으로 접근 → 3D lockon 마커 접근(depth) (YOLO 로 종류를 마커에)
//     → 3) 상자 · 이미 넣은 종류면 건너뛰고, 아니면 3D lockon 마커 pick(depth) → 넣기 (그 종류 회수통)
//   다시 하기: 접근은 두 번, 집기는 세 번까지 (그 물체를 건너뛴다). 들고 가다 떨어뜨리면 가장 가까운 3D 마커로 바로 간다.
//   스캔 중 대상 마커 (YOLO 종류가 나왔고 5 장 · 2 방향 넘게 본 것, 상자 · 넣은 종류 빼고) 가 찍히면 그 자리에서 멈추고 간다.
//   넣은 뒤 남은 마커 중 가까운 것으로 — 없으면 다음 탐색 지점 (search_11 → 12 → 13) 에서 형태 스캔 (스캔 중 찍히면 바로 따라간다).
//   더 없으면 다음 탐색 지점. 다 돌면 처음 자리로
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
  std::vector<srf::msgs::Point> skip;  // 건너뛸 물체 자리 (map) — 상자 · 이미 넣은 종류 · 여러 번 실패
  // 실패 횟수는 자리로 센다 (12 cm 안 = 같은 물체) — 이름으로 세면 마커가 지워졌다 새 번호로 생길 때마다 0 부터 다시 세서, 회수통 앞 헛것에
  //   50 분을 썼다 (shape_145 · 151 · 158 · 161 … 같은 자리, 사용자 2026-12-14)
  std::vector<std::pair<srf::msgs::Point, int>> tried;
  const auto fails = [&](const srf::msgs::Point& at) -> int& {
    for (auto& [p, n] : tried)
      if (std::hypot(p.x - at.x, p.y - at.y) < 0.12) return n;
    tried.push_back({at, 0});
    return tried.back().second;
  };
  auto placed = srf::Json::array();
  const auto stop = [&](const std::string& why) { return SkillEnd{alive(handle, generation) ? "failed" : "stopped", why}; };
  srf::Json out = srf::Json::object();  // 마지막 단계의 결과
  const auto step = [&](const char* what, const std::string& target, auto fn) {  // 단계 하나 + 로그
    out = srf::Json::object();
    const SkillEnd e = fn(out);
    logger().info("MissionManager: [분리수거] %s %s → %s: %s", what, target.c_str(), e.state.c_str(), e.detail.c_str());
    return e;
  };
  const auto here = [&] {
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    return srf::msgs::Point{t.x, t.y, 0.0};
  };
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  // 스캔할 자리: 지금 자리 → 3D 마커가 없으면 search_11 → search_12 → search_13 차례로 가서 형태 스캔 (사용자 2026-12-13)
  static const char* kSpots[] = {"", "search_11", "search_12", "search_13"};  // "" = 지금 자리
  // YOLO 는 처음부터 켜 둔다 (사용자 2026-12-14): 검출기가 형태 마커 곁 검출만 표로 모아 마커에 종류를 적는다 — 상자 · 넣은 종류는 다가가기 전에 뺀다
  set_watch(true);
  struct WatchOff {
    MissionManager& self;
    ~WatchOff() { self.recycle_ending_ = true, self.set_watch(false), self.recycle_ending_ = false; }
  } watch_off{*this};
  beep("mission_start");
  std::string ignore;
  for (const char* spot_name : kSpots) {
    if (wanted.empty() || !alive(handle, generation)) break;
    const std::string spot = *spot_name ? spot_name : "지금 자리";
    if (*spot_name) {
      const auto it = std::find_if(markers.markers.begin(), markers.markers.end(), [&](const auto& m) { return m.name == spot_name; });
      if (it == markers.markers.end()) {
        logger().warn("MissionManager: [분리수거] 탐색 지점 %s 마커가 없다 — 건너뛴다", spot_name);
        continue;
      }
      set_phase("탐색 지점", spot);
      std::string error;
      (void)arm_pose(handle, generation, {}, "cruise", error);
      if (drive(handle, generation, {{it->pose.position.x, it->pose.position.y, srf::tfmath::yaw_of(it->pose.orientation)}}, false, error) != Drive::Arrived) {
        if (!alive(handle, generation)) return stop("중지");
        logger().warn("MissionManager: [분리수거] %s 로 못 갔다 (%s) → 다음 지점", spot_name, error.c_str());
        continue;
      }
    }
    publish_status("running", "recycle", spot + " — 남은 종류 " + std::to_string(wanted.size()));
    // 형태 마커 중 가까운 대상 (건너뛸 자리 12 cm 안 · 상자 · 이미 넣은 종류는 빼고). sure = 스캔을 멈춰도 될 만큼 본 것 (YOLO 종류가 나왔고 5 장 · 2 방향 넘게 — 한 번 비친 헛것 · 아직 모르는 상자에 가지 않게)
    const auto pick_target = [&](bool sure) {
      std::optional<srf::msgs::MapMarker> target;
      srf::msgs::Point pos;
      try {
        pos = here();
      } catch (const std::exception&) {
        return target;  // TF 가 아직 없다
      }
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& m : markers_.markers) {
        const auto& p = m.pose.position;
        if (m.name.rfind("shape_", 0) != 0) continue;
        if (std::any_of(skip.begin(), skip.end(), [&](const auto& q) { return std::hypot(q.x - p.x, q.y - p.y) < 0.12; })) continue;
        const auto prop = [&](const char* key) {
          const auto it = std::find_if(m.properties.begin(), m.properties.end(), [&](const auto& kv) { return kv.key == key; });
          return it == m.properties.end() ? std::string() : it->value;
        };
        if (const auto klass = prop("class"); !klass.empty() && !wanted.count(klass)) continue;  // 상자 · 이미 넣은 종류 (YOLO 표)
        if (sure && (prop("class").empty() || std::atoi(prop("seen").c_str()) < 5 || std::atoi(prop("views").c_str()) < 2)) continue;  // 종류 (YOLO) 까지 나온 것만
        const auto d = [&](const srf::msgs::MapMarker& k) { return std::hypot(k.pose.position.x - pos.x, k.pose.position.y - pos.y); };
        if (!target || d(m) < d(*target)) target = m;
      }
      return target;
    };
    // 스캔하다 대상이 찍히면 그 자리에서 멈추고 간다 (사용자 2026-12-14 — 한 바퀴를 다 기다리지 않는다)
    {  // 이 탐색 지점 스캔은 한 번 — 남은 마커가 없으면 다음 탐색 지점 (사용자 2026-12-14)
      (void)step("형태 스캔", spot, [&](srf::Json& r) { return skill_shape_scan(handle, generation, r, [&] { return pick_target(true).has_value(); }); });
    while (!wanted.empty() && alive(handle, generation)) {
      const auto target = pick_target(false);
      if (!target) break;  // 더 없다 → 다음 탐색 지점
      const std::string name = target->name;
      const auto give_up = [&](const std::string& why) {
        logger().warn("MissionManager: [분리수거] %s 건너뛴다: %s", name.c_str(), why.c_str());
        skip.push_back(target->pose.position);
      };
      srf::Json args = srf::Json::object();
      args["target"] = name;
      args["x"] = target->pose.position.x;  // 마커가 지워져도 접근(depth) 이 그 자리 둘레를 다시 찾는다
      args["y"] = target->pose.position.y;
      if (step("다가가기", name, [&](srf::Json& r) { return skill_approach(handle, generation, args, r); }).state != "done") {
        if (!alive(handle, generation)) return stop("중지");
        if (++fails(target->pose.position) >= 2) give_up("두 번 못 다가갔다");
        continue;
      }
      auto fine = step("접근 (depth)", name, [&](srf::Json& r) { return skill_approach_fine(handle, generation, args, r); });
      if (fine.state != "done" && alive(handle, generation) && fine.detail.find("IK") != std::string::npos) {
        // 쥘 자리가 안 나온다 (벽 · 모서리에 붙었다) → 팔로 끌어내고 다시 접근 (depth) (사용자 2026-12-14)
        if (step("재정렬 (depth)", name, [&](srf::Json& r) { return skill_reorder_depth(handle, generation, args, r); }).state == "done")
          fine = step("접근 (depth)", name, [&](srf::Json& r) { return skill_approach_fine(handle, generation, args, r); });
      }
      if (fine.state != "done") {
        if (!alive(handle, generation)) return stop("중지");
        if (++fails(target->pose.position) >= 2) give_up("두 번 못 다가갔다");
        continue;
      }
      std::string klass = out["class"].as_string();  // 접근 (depth) 이 YOLO 로 센 종류
      if (klass.empty() && wanted.size() == 1) {  // 종류를 못 정했는데 남은 종류가 하나뿐 — 그것으로 본다 (투명 페트는 YOLO 표가 잘 안 모인다, 사용자 2026-12-14)
        klass = *wanted.begin();
        logger().info("MissionManager: [분리수거] %s 종류를 못 정했다 — 남은 종류가 %s 하나뿐이라 그것으로 집는다", name.c_str(), klass.c_str());
      }
      if (klass.empty()) {  // 못 정했다 — 영구로 빼지 않고 실패 한 번으로 센다
        if (++fails(target->pose.position) >= 3) give_up("세 번 종류를 못 정했다");
        continue;
      }
      if (klass == "box" || !wanted.count(klass)) {
        give_up(klass == "box" ? "상자" : "이미 넣은 종류 " + klass);
        continue;
      }
      if (step("집기 (depth)", name, [&](srf::Json& r) { return skill_pick_depth(handle, generation, args, r); }).state != "done") {
        if (!alive(handle, generation)) return stop("중지");
        if (++fails(target->pose.position) >= 3) give_up("세 번 못 집었다");
        continue;  // 다시 다가가 접근 (depth) 부터
      }
      // 집었다 → lock on 을 푼다. 집은 물체의 마커는 그 자리를 다시 볼 때 카메라가 비어 있음을 보고 지운다 (안 지워져도 건너뛸 자리에 넣어 다시 안 고른다)
      (void)call_service<srf::msgs::String, srf::msgs::String>("object_detector/shape_lock", srf::msgs::String{"{\"name\":\"\"}"});
      skip.push_back(target->pose.position);
      srf::Json place_args = srf::Json::object();
      place_args["category"] = klass;
      auto put = step("넣기", klass, [&](srf::Json& r) { return skill_place(handle, generation, place_args, r); });
      // 넣으러 가다 막혔다 (길 · 멈춤) — 아직 쥐고 있으면 내려놓지 않고 넣기를 다시 한다 (두 번 더). 쥔 것을 바닥에 놓고 다음으로 갔다 (사용자 2026-12-14)
      for (int again = 0; again < 2 && put.state != "done" && alive(handle, generation) && put.detail.find("떨어뜨렸다") == std::string::npos; ++again) {
        std::string why;
        const auto held = holding(why);
        if (held && !*held) break;  // 빈손이다 — 아래에서 센다
        logger().warn("MissionManager: [분리수거] 넣기 실패 (%s) — 아직 쥐고 있다 (%s) → 넣기를 다시", put.detail.c_str(), why.c_str());
        {
          std::lock_guard<std::mutex> lock(mutex_);
          held_category_ = klass;
        }
        put = step("넣기", klass, [&](srf::Json& r) { return skill_place(handle, generation, place_args, r); });
      }
      if (put.state != "done") {
        if (!alive(handle, generation)) return stop("중지");
        if (put.detail.find("떨어뜨렸다") != std::string::npos || put.detail.find("통 밖에 떨어졌다") != std::string::npos) {
          skip.pop_back();  // 집은 자리를 건너뛸 자리에서 뺀다 — 떨어진 것이 그 둘레면 다시 고른다
          continue;
        }  // 놓았다 — 바닥에 떨어진 것 (새 마커) 을 다시 고른다
        if (put.detail.find("떨어뜨렸다") == std::string::npos) {  // 떨어뜨린 것은 그대로 가까운 마커를 다시 고른다. 그 밖은 바닥에 내려놓고 센다
          (void)release(handle, generation, ignore);
          if (++fails(target->pose.position) >= 3) give_up("세 번 못 넣었다");
        }
        continue;
      }
      beep("mission_dropped");
      wanted.erase(klass);
      placed.push(name + "=" + klass);
      logger().info("MissionManager: [분리수거] %s 를 %s 회수통에 넣었다 — 남은 종류 %zu", name.c_str(), klass.c_str(), wanted.size());
      // 회수통에서 바로 다음 루프 — 남은 3D 마커 중 가까운 것으로 간다 (스캔 자리로 돌아가지 않는다, 사용자 2026-12-14)
    }
      if (!wanted.empty() && alive(handle, generation)) logger().info("MissionManager: [분리수거] 남은 마커가 없다 → 다음 탐색 지점에서 형태 스캔");
    }
  }
  std::string left;
  for (const auto& w : wanted) left += (left.empty() ? "" : " · ") + w;
  result["placed"] = placed;
  result["missing"] = left;
  if (const auto home = std::find_if(markers.markers.begin(), markers.markers.end(), [](const auto& m) { return m.name == "robot_home"; }); home != markers.markers.end()) {
    (void)arm_pose(handle, generation, {}, "cruise", ignore);
    (void)drive(handle, generation, {{home->pose.position.x, home->pose.position.y, srf::tfmath::yaw_of(home->pose.orientation)}}, false, ignore);
    (void)arm_pose(handle, generation, {}, "stow", ignore);
  }
  if (!alive(handle, generation)) return stop("중지");
  return {"done", wanted.empty() ? "세 종류를 다 넣었다" : "다 돌았다 — 못 넣은 종류: " + left};
}

}  // namespace srf_recycling_ws
