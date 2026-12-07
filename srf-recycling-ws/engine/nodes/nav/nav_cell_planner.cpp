#include "nav_cell_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "srf/nodes/map/map_marker.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

std::pair<srf::msgs::Point, srf::msgs::Point> gate_ends(const srf::msgs::MapZone& gate, const srf::msgs::MapZone& from,
                                                        const srf::msgs::MapZone& to) {
  const double dx = to.pose.position.x - from.pose.position.x, dy = to.pose.position.y - from.pose.position.y;
  if (gate.shape == "path" && gate.polygon.size() >= 2) {  // 선: 두 점, from 셀 쪽 점 먼저
    srf::msgs::Point p = gate.polygon.front(), q = gate.polygon.back();
    const bool p_in_to = srf::nodes::zone_contains(to, p.x, p.y) && !srf::nodes::zone_contains(from, p.x, p.y);
    if (p_in_to || (!srf::nodes::zone_contains(from, p.x, p.y) && (q.x - p.x) * dx + (q.y - p.y) * dy < 0)) std::swap(p, q);
    return {p, q};
  }
  const srf::msgs::Point c{gate.pose.position.x, gate.pose.position.y, 0.0};
  const double yaw = srf::tfmath::yaw_of(gate.pose.orientation);
  const auto in = [](const srf::msgs::MapZone& z, const srf::msgs::Point& p) { return srf::nodes::zone_contains(z, p.x, p.y); };
  std::pair<srf::msgs::Point, srf::msgs::Point> best{c, c};
  double best_score = -1.0;
  for (int axis = 0; axis < 2; ++axis) {  // 상자의 두 축 중 하나: 한 끝은 from 셀에만, 다른 끝은 to 셀에만 들면 그 축 (아니면 셀 가운데를 잇는 방향에 가까운 축)
    const double a = yaw + axis * M_PI / 2, half = (axis ? gate.size.y : gate.size.x) / 2;
    srf::msgs::Point p{c.x - half * std::cos(a), c.y - half * std::sin(a), 0.0}, q{c.x + half * std::cos(a), c.y + half * std::sin(a), 0.0};
    if ((q.x - p.x) * dx + (q.y - p.y) * dy < 0) std::swap(p, q);  // p 가 from 쪽
    const bool split = in(from, p) && !in(to, p) && in(to, q) && !in(from, q);
    const double score = (split ? 10.0 : 0.0) + std::abs(std::cos(a) * dx + std::sin(a) * dy) / std::max(1e-9, std::hypot(dx, dy));
    if (score > best_score) best_score = score, best = {p, q};
  }
  return best;
}

std::optional<CellPlan> plan_cells(const srf::msgs::MapMarkers& markers, const srf::msgs::Pose2D& start, const srf::msgs::Pose2D& goal,
                                   std::string& error) {
  std::vector<const srf::msgs::MapZone*> cells, gates;
  for (const auto& z : markers.zones) {
    if (z.kind == "cell") cells.push_back(&z);
    if (z.kind == "gate") gates.push_back(&z);
  }
  const auto cell_at = [&](double x, double y) -> int {
    for (std::size_t i = 0; i < cells.size(); ++i) {
      if (srf::nodes::zone_contains(*cells[i], x, y)) return static_cast<int>(i);
    }
    return -1;
  };
  const int from = cell_at(start.x, start.y), to = cell_at(goal.x, goal.y);
  if (cells.empty()) error = "셀이 없다 (미션-마커에서 셀을 긋는다)";
  else if (from < 0) error = "로봇이 셀 밖에 있다";
  else if (to < 0) error = "목표가 셀 밖이다";
  if (!error.empty()) return std::nullopt;

  // 점: 0 = 출발, 1 = 목표, 2.. = 게이트 가운데. 셀마다 그 셀에 닿는 점들
  struct Node {
    double x, y;
    std::vector<int> cells;
    std::string name;  // 게이트 이름 (출발·목표는 비움)
    const srf::msgs::MapZone* zone = nullptr;  // 게이트 구역
  };
  std::vector<Node> nodes{{start.x, start.y, {from}, ""}, {goal.x, goal.y, {to}, ""}};
  for (const auto* gate : gates) {
    // 선 게이트 (path): 두 점. 상자 게이트: 바닥 네 꼭짓점
    auto points = gate->shape == "path" ? std::vector<srf::msgs::Point>(gate->polygon.begin(), gate->polygon.end()) : srf::nodes::zone_footprint(*gate);
    if (points.empty()) continue;
    double cx = 0, cy = 0;
    for (const auto& p : points) cx += p.x / static_cast<double>(points.size()), cy += p.y / static_cast<double>(points.size());
    points.push_back({cx, cy, 0.0});
    Node n{cx, cy, {}, gate->name, gate};
    for (std::size_t c = 0; c < cells.size(); ++c) {
      for (const auto& p : points) {
        if (srf::nodes::zone_contains(*cells[c], p.x, p.y)) {
          n.cells.push_back(static_cast<int>(c));
          break;
        }
      }
    }
    if (n.cells.size() >= 2) nodes.push_back(std::move(n));  // 두 셀을 잇는 게이트만
  }
  const auto share = [&](const Node& a, const Node& b) -> int {
    for (const int c : a.cells)
      for (const int d : b.cells)
        if (c == d) return c;
    return -1;
  };
  // Dijkstra (점이 몇 개뿐이다)
  const std::size_t n = nodes.size();
  std::vector<double> cost(n, std::numeric_limits<double>::infinity());
  std::vector<int> prev(n, -1);
  std::vector<bool> done(n, false);
  cost[0] = 0.0;
  for (std::size_t step = 0; step < n; ++step) {
    int u = -1;
    for (std::size_t i = 0; i < n; ++i)
      if (!done[i] && (u < 0 || cost[i] < cost[static_cast<std::size_t>(u)])) u = static_cast<int>(i);
    if (u < 0 || std::isinf(cost[static_cast<std::size_t>(u)])) break;
    done[static_cast<std::size_t>(u)] = true;
    if (u == 1) break;
    for (std::size_t v = 0; v < n; ++v) {
      if (done[v] || share(nodes[static_cast<std::size_t>(u)], nodes[v]) < 0) continue;
      const double c = cost[static_cast<std::size_t>(u)] + std::hypot(nodes[v].x - nodes[static_cast<std::size_t>(u)].x, nodes[v].y - nodes[static_cast<std::size_t>(u)].y);
      if (c < cost[v]) cost[v] = c, prev[v] = u;
    }
  }
  if (std::isinf(cost[1])) {
    error = "게이트로 이어진 길이 없다 (" + cells[static_cast<std::size_t>(from)]->name + " → " + cells[static_cast<std::size_t>(to)]->name + ")";
    return std::nullopt;
  }
  std::vector<int> path;
  for (int v = 1; v >= 0; v = prev[static_cast<std::size_t>(v)]) path.insert(path.begin(), v);
  CellPlan plan;
  plan.cells.push_back(cells[static_cast<std::size_t>(from)]->name);
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto& a = nodes[static_cast<std::size_t>(path[i - 1])];
    const auto& b = nodes[static_cast<std::size_t>(path[i])];
    if (path[i] >= 2) plan.gates.push_back(b.name);
    const int c = share(a, b);
    if (plan.cells.back() != cells[static_cast<std::size_t>(c)]->name) plan.cells.push_back(cells[static_cast<std::size_t>(c)]->name);
    if (path[i] == 1) {
      plan.names.push_back("목표");
      plan.waypoints.push_back(goal);
    } else {
      // 게이트 = 경유: 게이트 상자의 두 끝 (들어오는 셀 쪽 → 나가는 셀 쪽) 을 차례로 지난다. 각 점은 다음 점을 본다
      const auto& next = nodes[static_cast<std::size_t>(path[i + 1])];
      const auto [p, q] = gate_ends(*b.zone, *cells[static_cast<std::size_t>(c)], *cells[static_cast<std::size_t>(share(b, next))]);
      plan.names.push_back(b.name);
      plan.waypoints.push_back({p.x, p.y, std::atan2(q.y - p.y, q.x - p.x)});
      plan.names.push_back(b.name);
      plan.waypoints.push_back({q.x, q.y, std::atan2(next.y - q.y, next.x - q.x)});
    }
  }
  if (plan.cells.back() != cells[static_cast<std::size_t>(to)]->name) plan.cells.push_back(cells[static_cast<std::size_t>(to)]->name);
  return plan;
}

std::optional<CellPlan> plan_cell_route(const srf::msgs::MapMarkers& markers, const srf::msgs::Pose2D& start,
                                        const std::vector<std::string>& cells, std::string& error) {
  std::vector<srf::msgs::Pose2D> centers;
  for (const auto& name : cells) {
    const auto it = std::find_if(markers.zones.begin(), markers.zones.end(), [&](const auto& z) { return z.kind == "cell" && z.name == name; });
    if (it == markers.zones.end()) {
      error = "없는 셀: " + name;
      return std::nullopt;
    }
    centers.push_back({it->pose.position.x, it->pose.position.y, 0.0});
  }
  if (centers.empty()) {
    error = "셀 목록이 비었다";
    return std::nullopt;
  }
  for (std::size_t i = 0; i < centers.size(); ++i) {  // 가운데에서는 다음 셀을 본다 (마지막은 들어온 방향)
    const auto& a = i + 1 < centers.size() ? centers[i] : (i ? centers[i - 1] : start);
    const auto& b = i + 1 < centers.size() ? centers[i + 1] : centers[i];
    centers[i].theta = std::atan2(b.y - a.y, b.x - a.x);
  }
  CellPlan route;
  srf::msgs::Pose2D at = start;
  for (const auto& goal : centers) {
    const auto leg = plan_cells(markers, at, goal, error);
    if (!leg) return std::nullopt;
    for (const auto& c : leg->cells)
      if (route.cells.empty() || route.cells.back() != c) route.cells.push_back(c);
    route.gates.insert(route.gates.end(), leg->gates.begin(), leg->gates.end());
    route.waypoints.insert(route.waypoints.end(), leg->waypoints.begin(), leg->waypoints.end());
    route.names.insert(route.names.end(), leg->names.begin(), leg->names.end());
    route.names.back() = cells[static_cast<std::size_t>(&goal - centers.data())];  // 그 셀 가운데
    at = goal;
  }
  return route;
}

srf::msgs::nav2::NavigateThroughPosesGoal through_poses_goal(const CellPlan& plan, const srf::msgs::Header& header) {
  srf::msgs::nav2::NavigateThroughPosesGoal nav;
  for (const auto& w : plan.waypoints) {
    srf::msgs::PoseStamped pose;
    pose.header = header;
    pose.pose.position = {w.x, w.y, 0.0};
    pose.pose.orientation = srf::tfmath::from_yaw(w.theta);
    nav.poses.push_back(pose);
  }
  return nav;
}

NavCellPlanner::NavCellPlanner(srf::Context& context) : Node(context, "nav_cell_planner") {
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  through_ = std::make_unique<ThroughClient>(context, srf::msgs::nav2::NAVIGATE_THROUGH_POSES_ACTION);
  compute_ = std::make_unique<ComputeClient>(context, srf::msgs::nav2::COMPUTE_PATH_THROUGH_POSES_ACTION);
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
  }, srf::QOS_LATCHED);
  create_service<srf::msgs::String, srf::msgs::String>("nav_cell/plan", [this](const srf::msgs::String& r) { return handle(r, Mode::Plan); });
  create_service<srf::msgs::String, srf::msgs::String>("nav_cell/goto", [this](const srf::msgs::String& r) { return handle(r, Mode::Go); });
  create_service<srf::msgs::String, srf::msgs::String>("nav_cell/preview", [this](const srf::msgs::String& r) { return handle(r, Mode::Preview); });
  create_service<srf::msgs::String, srf::msgs::String>("nav_cell/cancel", [this](const srf::msgs::String&) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool had = goal_ != nullptr;
    if (goal_) (void)goal_->cancel();
    goal_.reset();
    return srf::msgs::String{had ? R"({"ok":true})" : R"({"ok":false,"error":"보낸 것이 없다"})"};
  });
  logger().info("NavCellPlanner: ready (service=nav_cell/plan|goto|preview|cancel)");
}

srf::msgs::String NavCellPlanner::handle(const srf::msgs::String& request, Mode mode) {
  const bool go = mode == Mode::Go;
  srf::Json out = srf::Json::object();
  const auto fail = [&](const std::string& error) {
    out["ok"] = false;
    out["error"] = error;
    return srf::msgs::String{out.dump()};
  };
  const auto params = srf::Json::parse(request.data);
  const auto pose_of = [](const srf::Json& j) -> std::optional<srf::msgs::Pose2D> {
    if (!j["x"].is_number() || !j["y"].is_number()) return std::nullopt;
    return srf::msgs::Pose2D{j["x"].as_double(), j["y"].as_double(), j["yaw"].as_double(0.0)};
  };
  if (!params) return fail("JSON 이 아니다");
  // preview 는 {start, goal}, plan·goto 는 {x, y, yaw?} (출발 = 지금 로봇). 목표 대신 cells (셀 목록) 도 된다
  std::vector<std::string> route_cells;
  if ((*params)["cells"].is_array()) {
    for (const auto& c : (*params)["cells"].as_array()) route_cells.push_back(c.as_string());
  }
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  const auto goal_in = route_cells.empty() ? (mode == Mode::Preview ? pose_of((*params)["goal"]) : pose_of(*params))
                                           : std::optional<srf::msgs::Pose2D>(srf::msgs::Pose2D{});
  if (!goal_in) return fail(mode == Mode::Preview ? "{start:{x,y,yaw?}, goal:{x,y,yaw?}} 또는 {cells:[...]} 가 필요하다" : "{x, y, yaw?} 또는 {cells:[...]} 가 필요하다");
  const srf::msgs::Pose2D goal = *goal_in;
  srf::msgs::Pose2D start;
  if (mode == Mode::Preview) {
    auto s = pose_of((*params)["start"]);
    if (!s && !route_cells.empty()) {  // 셀 목록 미리보기: 시작을 안 주면 첫 셀 가운데에서
      for (const auto& z : markers.zones)
        if (z.kind == "cell" && z.name == route_cells.front()) s = srf::msgs::Pose2D{z.pose.position.x, z.pose.position.y, 0.0};
    }
    if (!s) return fail("start {x, y, yaw?} 가 필요하다");
    start = *s;
  } else {
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
      start = {t.translation.x, t.translation.y, srf::tfmath::yaw_of(t.rotation)};
    } catch (const std::exception& e) {
      return fail(std::string("로봇 위치 (map←base_link) 가 없다: ") + e.what());
    }
  }
  std::string error;
  const auto plan = route_cells.empty() ? plan_cells(markers, start, goal, error) : plan_cell_route(markers, start, route_cells, error);
  if (!plan) return fail(error);
  out["ok"] = true;
  out["cells"] = srf::Json::array();
  for (const auto& c : plan->cells) out["cells"].push(c);
  out["gates"] = srf::Json::array();
  for (const auto& g : plan->gates) out["gates"].push(g);
  out["waypoints"] = srf::Json::array();
  for (std::size_t i = 0; i < plan->waypoints.size(); ++i) {
    const auto& w = plan->waypoints[i];
    srf::Json p = srf::Json::object();
    p["x"] = w.x;
    p["y"] = w.y;
    p["yaw"] = w.theta;
    p["name"] = plan->names[i];
    out["waypoints"].push(std::move(p));
  }
  const auto nav = through_poses_goal(*plan, srf::msgs::Header{now(), "map"});
  if (mode == Mode::Preview) {  // bt_navigator compute_path_through_poses 가 낸 진짜 경로. 구간 (웨이포인트 사이) 마다 물어 막힌 곳을 안다
    out["path"] = srf::Json::array();
    srf::msgs::PoseStamped from;
    from.header = srf::msgs::Header{now(), "map"};
    from.pose.position = {start.x, start.y, 0.0};
    from.pose.orientation = srf::tfmath::from_yaw(start.theta);
    for (std::size_t i = 0; i < nav.poses.size(); ++i) {
      srf::msgs::nav2::ComputePathThroughPosesGoal compute;
      compute.goals = {nav.poses[i]};
      compute.start = from;
      compute.use_start = true;
      std::string leg_error;
      try {
        const auto handle = compute_->send_goal(compute);
        if (!handle->accepted()) throw std::runtime_error("bt_navigator 가 거부");
        const auto done = handle->result(10.0);
        const auto* r = std::any_cast<srf::msgs::nav2::ComputePathThroughPosesResult>(&done.result);
        if (r == nullptr) throw std::runtime_error("bt_navigator 답이 없다 (10 s)");
        if (r->error_code != 0) throw std::runtime_error(r->error_msg.empty() ? "경로 없음 (code " + std::to_string(r->error_code) + ")" : r->error_msg);
        for (const auto& p : r->path.poses) {
          srf::Json xy = srf::Json::array();
          xy.push(std::round(p.pose.position.x * 1000.0) / 1000.0);
          xy.push(std::round(p.pose.position.y * 1000.0) / 1000.0);
          out["path"].push(std::move(xy));
        }
      } catch (const std::exception& e) {
        leg_error = e.what();
      }
      if (!leg_error.empty()) {  // 이 구간이 막혔다: 앞 웨이포인트 (-1 = 시작) → i
        srf::Json blocked = srf::Json::object();
        blocked["from"] = static_cast<double>(i) - 1.0;
        blocked["to"] = static_cast<double>(i);
        blocked["error"] = leg_error;
        out["blocked"] = std::move(blocked);
        out["path_error"] = (i ? plan->names[i - 1] : std::string("시작")) + " → " + plan->names[i] + ": " + leg_error;
        break;
      }
      from = nav.poses[i];
    }
  }
  if (go) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (goal_) (void)goal_->cancel();
    goal_ = through_->send_goal(nav);
    out["accepted"] = goal_->accepted();
    logger().info("NavCellPlanner: 셀 %zu 개 · 웨이포인트 %zu 개 → navigate_through_poses (%s)", plan->cells.size(), plan->waypoints.size(),
                  goal_->accepted() ? "받음" : "거부");
  }
  return srf::msgs::String{out.dump()};
}

}  // namespace srf_recycling_ws
