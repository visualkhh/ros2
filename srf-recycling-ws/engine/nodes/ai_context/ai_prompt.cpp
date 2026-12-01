#include "ai_prompt.hpp"

#include <sstream>

#include "srf/util/strings.hpp"

namespace srf_recycling_ws {
namespace {

std::string num(const srf::Json& value, int digits = 2) {
  return value.is_number() ? srf::strings::fixed(value.as_double(), digits) : "?";
}

std::string list(const srf::Json& values, int digits = 2) {
  std::string out = "[";
  for (const auto& v : values.as_array()) out += (out.size() > 1 ? ", " : "") + num(v, digits);
  return out + "]";
}

std::string props(const srf::Json& object) {
  std::string out;
  for (const auto& [key, value] : object.as_object()) {
    out += " " + key + "=" + (value.is_string() ? value.as_string() : value.dump());
  }
  return out;
}

}  // namespace

std::string context_prompt(const srf::Json& c) {
  std::ostringstream out;
  if (!c.is_object() || c.as_object().empty()) {
    out << "## Robot context\n(unknown — robot_context not received yet; do not assume anything about the robot)\n";
    return out.str();
  }
  out << "## Time (local)\n" << c["time"].as_string("?") << "\n\n";
  const auto& pose = c["pose"];
  out << "## Robot\n";
  out << "pose (" << pose["frame"].as_string("?") << "): x=" << num(pose["x"]) << " y=" << num(pose["y"])
      << " yaw=" << num(pose["yaw"]) << " rad · velocity v=" << num(c["velocity"]["linear"])
      << " m/s w=" << num(c["velocity"]["angular"]) << " rad/s\n";
  const auto& robot = c["robot"];
  out << "size: footprint " << list(robot["footprint"]) << " m, height " << num(robot["height"])
      << " m, arm reach " << num(robot["arm_reach"]) << " m from arm base " << list(robot["arm_base"]) << "\n";

  const auto& map = c["map"];
  out << "\n## Map\n";
  if (map.is_object()) {
    out << "name: " << map["name"].as_string("(unsaved)") << " · slam: " << map["slam"].as_string("?") << " · size "
        << num(map["width_m"], 1) << " x " << num(map["height_m"], 1) << " m (resolution " << num(map["resolution"], 3)
        << " m) origin " << list(map["origin"]) << "\n";
  } else {
    out << "(no map)\n";
  }

  out << "\n## Known places (map markers; the ONLY places that exist — frame map, meters)\n";
  if (c["markers"].as_array().empty()) out << "(none)\n";
  for (const auto& m : c["markers"].as_array()) {
    out << "- " << m["name"].as_string() << " (" << m["kind"].as_string() << ") at " << list(m["xy"]) << " yaw "
        << num(m["yaw"]) << props(m["properties"]) << "\n";
  }
  for (const auto& z : c["zones"].as_array()) {
    out << "- zone " << z["name"].as_string() << " (" << z["kind"].as_string() << ")" << props(z["properties"]) << "\n";
  }

  out << "\n## Objects seen by the camera (VLM detect; only these were actually seen)\n";
  const auto& objects = c["objects"];
  if (!objects.is_object() || objects["items"].as_array().empty()) {
    out << "(none" << (objects.is_object() ? ", last look " + num(objects["age"], 0) + " s ago" : ", not looked yet")
        << ")\n";
  } else {
    out << "last look " << num(objects["age"], 0) << " s ago\n";
    for (const auto& o : objects["items"].as_array()) {
      out << "- " << o["category"].as_string("?") << " " << o["label"].as_string() << " bbox " << list(o["bbox"], 0);
      if (o.contains("base_xyz")) out << " base_link " << list(o["base_xyz"]);
      if (o.contains("map_xyz")) out << " map " << list(o["map_xyz"]);
      if (!o.contains("base_xyz")) out << " (no depth — 3D unknown)";
      out << "\n";
    }
  }

  const auto& job = c["job"];
  out << "\n## Current job\n";
  if (job.is_object() && !job["text"].as_string().empty()) {
    out << "\"" << job["text"].as_string() << "\" · " << job["state"].as_string() << "\n";
    for (const auto& task : job["tasks"].as_array()) {
      out << "  - [" << task["state"].as_string() << "] " << task["text"].as_string();
      if (!task["error"].as_string().empty()) out << " (" << task["error"].as_string() << ")";
      out << "\n";
    }
  } else {
    out << "(idle)\n";
  }
  // 동시에 도는 다른 job (서로 무관한 일은 같이 한다)
  if (c["jobs"].as_array().size() > 1) {
    out << "running now (in parallel):\n";
    for (const auto& running : c["jobs"].as_array()) {
      out << "  * \"" << running["text"].as_string() << "\" · " << running["state"].as_string() << "\n";
    }
  }

  out << "\n## Schedules (scheduler; names usable in schedule_* tasks)\n";
  if (c["schedules"].as_array().empty()) out << "(none)\n";
  for (const auto& j : c["schedules"].as_array()) {
    out << "- " << j["name"].as_string() << ": " << j["cron"].as_string() << " -> \"" << j["goal"].as_string() << "\""
        << (j["enabled"].as_bool(true) ? "" : " (off)") << " next " << j["next_run"].as_string("-") << " last "
        << j["last_state"].as_string("-") << (j["running"].as_bool() ? " RUNNING" : "") << "\n";
  }

  const auto& tf = c["tf"];
  out << "\n## TF\n";
  out << "map->base: " << (tf["map_base"].as_bool() ? "ok" : "missing") << " · odom->base: "
      << (tf["odom_base"].as_bool() ? "ok" : "missing") << " · camera in base_link " << list(tf["camera"])
      << " · gripper tip (TCP) in base_link " << list(tf["tcp"]) << "\n";
  if (!tf["frames"].as_string().empty()) out << "frames (child<-parent): " << tf["frames"].as_string() << "\n";

  out << "\n## Sensors and actuators\n";
  const auto& lidar = c["lidar"];
  out << "lidar: " << (lidar["ok"].as_bool() ? "ok" : "NO DATA") << " · nearest front " << num(lidar["front"])
      << " left " << num(lidar["left"]) << " right " << num(lidar["right"]) << " rear " << num(lidar["rear"]) << " m\n";
  const auto& camera = c["camera"];
  out << "camera: color " << (camera["color_ok"].as_bool() ? camera["color"].as_string() : "NO DATA") << " · depth "
      << (camera["depth_ok"].as_bool() ? camera["depth"].as_string() : "NO DATA") << " · depth min "
      << num(camera["depth_min"]) << " median " << num(camera["depth_median"]) << " m\n";
  const auto& arm = c["arm"];
  out << "arm: " << (arm["ok"].as_bool() ? "ok" : "NO DATA") << " joints " << list(arm["joints"]) << " rad · gripper "
      << num(arm["gripper"], 3) << " m · max temp " << num(arm["max_temperature"], 0) << " C\n";
  const auto& wheels = c["wheels"];
  out << "wheels: " << (wheels["ok"].as_bool() ? "ok" : "NO DATA") << " vel l " << num(wheels["left_vel"]) << " r "
      << num(wheels["right_vel"]) << " m/s\n";
  out << "battery: " << num(c["battery"]["percent"], 0) << "% " << num(c["battery"]["voltage"], 1) << " V\n";
  out << "AI servers:";
  for (const char* name : {"llm", "vlm", "vla"}) {
    const auto& s = c["servers"][name];
    out << " " << name << "=" << (!s["enabled"].as_bool() ? "off" : s["ok"].as_bool() ? "ok" : "DOWN");
  }
  out << "\n";
  return out.str();
}

}  // namespace srf_recycling_ws
