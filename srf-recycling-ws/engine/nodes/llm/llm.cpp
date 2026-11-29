#include "llm.hpp"

#include <set>
#include <sstream>
#include <utility>

#include "srf/tf/math.hpp"
#include "srf/util/base64.hpp"
#include "srf/util/strings.hpp"

#include "llm_plan.hpp"

namespace srf_recycling_ws {

namespace {

std::string failure(const std::string& error) {
  srf::Json out = srf::Json::object();
  out["ok"] = false;
  out["error"] = error;
  return out.dump();
}

constexpr const char* kRole =
    R"(You are the task planner of a mobile manipulator robot running SRF (a ROS 2-like framework):
TurtleBot3 Waffle Pi base + OpenMANIPULATOR-X arm + Intel RealSense D435 camera, working in a recycling facility.
The user speaks Korean or English. Choose exactly ONE skill from the skill list that does what the user wants,
and fill its arguments. If nothing fits, the request is unsafe, or it is impossible from the current robot state,
return intent "unsupported" with a short reason. Never invent skills, places or arguments that are not listed.
go_to needs a name from the known places list; remember_place and save_map take the NEW name the user said
(never copy a known place name for them). Follow the examples: they show the exact JSON for typical requests.
Example of something no skill does: "오늘 날씨 어때?" -> {"intent":"unsupported","reason":"날씨는 알 수 없어요"}
Reply with the JSON object only.)";

}  // namespace

Llm::Llm(srf::Context& context, std::string url, std::string model, double timeout_s, std::string camera_topic,
         bool include_image)
    : Node(context, "llm"),
      client_(std::make_unique<OllamaClient>(std::move(url), model, timeout_s)),
      model_(model),
      camera_topic_(std::move(camera_topic)),
      include_image_(include_image) {
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  context_subscription_ = subscribe<srf::msgs::String>(
      "robot_context", [this](const srf::msgs::String& m) {
        std::lock_guard<std::mutex> lock(mutex_);
        robot_context_ = m.data;
      }, srf::QOS_DEFAULT);
  skills_subscription_ = subscribe<srf::msgs::String>(
      "coordinator/skills", [this](const srf::msgs::String& m) {
        const auto skills = srf::Json::parse(m.data);
        if (!skills || !skills->is_array()) return;
        std::lock_guard<std::mutex> lock(mutex_);
        skills_ = *skills;
      }, srf::QOS_LATCHED);
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>(
      "map_markers", [this](const srf::msgs::MapMarkers& m) {
        std::lock_guard<std::mutex> lock(mutex_);
        markers_ = m;
      }, srf::QOS_LATCHED);
  if (include_image_) {
    image_subscription_ = subscribe<srf::msgs::Image>(
        camera_topic_, [this](const srf::msgs::Image& m) {
          std::lock_guard<std::mutex> lock(mutex_);
          image_ = m;
          image_seen_ = true;
        }, srf::QOS_SENSOR_DATA);
  }
  create_service<srf::msgs::String, srf::msgs::String>("llm/parse", [this](const srf::msgs::String& request) {
    const std::string text = srf::strings::trim(request.data);
    if (text.empty()) return srf::msgs::String{failure("빈 명령")};
    return srf::msgs::String{parse(text)};
  });
  logger().info("Llm: ready (service=llm/parse, model=%s) — 규칙 없이 LLM 만", model_.c_str());
}

Llm::~Llm() { shutdown(); }

// 출력 스키마: 스킬마다 객체 하나를 anyOf 로 → 고른 스킬의 인자만 쓸 수 있고 필수 인자(required)를 빠뜨릴 수 없다.
//   키 순서 = 생성 순서 (Ollama format 문법은 required 키를 properties 순서대로 먼저 쓰게 한다):
//   intent 를 맨 앞에 → 무엇을 할지 먼저 고르고, 그다음 그 스킬의 필수 인자, 나머지 인자.
srf::Json Llm::schema() {
  const auto object = [](const std::string& name, const srf::Json& args) {
    srf::Json properties = srf::Json::object();
    srf::Json required = srf::Json::array();
    properties["intent"]["type"] = "string";
    properties["intent"]["enum"].push(name);
    required.push("intent");
    for (const auto& [key, arg] : args.as_object()) {
      srf::Json property = srf::Json::object();
      property["type"] = arg["type"].as_string("string");
      if (arg.contains("enum")) property["enum"] = arg["enum"];
      if (arg.contains("description")) property["description"] = arg["description"];
      properties[key] = std::move(property);
      if (arg["required"].as_bool()) required.push(key);
    }
    srf::Json out = srf::Json::object();
    out["type"] = "object";
    out["properties"] = std::move(properties);
    out["required"] = std::move(required);
    return out;
  };
  srf::Json any = srf::Json::array();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& skill : skills_.as_array()) any.push(object(skill["name"].as_string(), skill["args"]));
  }
  srf::Json unsupported = srf::Json::object();
  unsupported["reason"]["type"] = "string";
  unsupported["reason"]["description"] = "why no skill fits, short, in the user's language";
  unsupported["reason"]["required"] = true;
  any.push(object("unsupported", unsupported));
  srf::Json out = srf::Json::object();
  out["anyOf"] = std::move(any);
  return out;
}

std::string Llm::system_prompt() {
  std::ostringstream out;
  out << kRole << "\n\n## Skills (intent = name)\n";
  srf::msgs::MapMarkers markers;
  std::string robot;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& skill : skills_.as_array()) {
      out << "- " << skill["name"].as_string() << ": " << skill["description"].as_string();
      if (!skill["args"].as_object().empty()) out << " args=" << skill["args"].dump();
      out << "\n";
      for (const auto& e : skill["examples"].as_array()) {
        out << "    \"" << e["say"].as_string() << "\" -> " << e["plan"].dump() << "\n";
      }
    }
    markers = markers_;
    robot = robot_context_;
  }
  out << "\n## Known places (map markers, frame map, meters)\n";
  if (markers.markers.empty()) out << "(none)\n";
  for (const auto& m : markers.markers) {
    out << "- " << m.name << " (" << m.kind << ") at [" << srf::strings::fixed(m.pose.position.x, 2) << ", "
        << srf::strings::fixed(m.pose.position.y, 2) << "]";
    for (const auto& p : m.properties) out << " " << p.key << "=" << p.value;  // role=start 등
    out << "\n";
  }
  for (const auto& z : markers.zones) out << "- zone " << z.name << " (" << z.kind << ")\n";
  out << "\n## TF\n";
  for (const char* frame : {"map", "odom"}) {
    try {
      const auto t = tf_buffer_.lookup_transform(frame, "base_footprint");
      out << "robot pose in " << frame << ": x=" << srf::strings::fixed(t.transform.translation.x, 2)
          << " y=" << srf::strings::fixed(t.transform.translation.y, 2)
          << " yaw=" << srf::strings::fixed(srf::tfmath::yaw_of(t.transform.rotation), 2) << " rad\n";
      break;
    } catch (const std::exception&) {
      if (std::string(frame) == "odom") out << "robot pose: unknown (no map/odom TF)\n";
    }
  }
  std::string tree;
  for (const auto& frame : tf_buffer_.all_frames()) {
    if (const auto parent = tf_buffer_.parent_of(frame)) tree += (tree.empty() ? "" : ", ") + frame + "<-" + *parent;
  }
  out << "frames (child<-parent): " << (tree.empty() ? "(none)" : tree) << "\n";
  out << "\n## Robot state (lidar, arm, battery, camera, AI servers)\n" << (robot.empty() ? "(unknown)" : robot) << "\n";
  // 지금 이 로봇에서 쓸 수 있는 인터페이스 (srf 그래프)
  std::set<std::string> actions, services;
  for (const auto& name : context().services().names()) {
    const std::string suffix = "/send_goal";
    if (name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
      actions.insert(name.substr(0, name.size() - suffix.size()));
    } else if (name.find("/cancel_goal") == std::string::npos && name.find("/get_result") == std::string::npos &&
               name.find("parameter") == std::string::npos) {
      services.insert(name);
    }
  }
  const auto join = [](const auto& items) {
    std::string text;
    for (const auto& item : items) text += (text.empty() ? "" : ", ") + item;
    return text;
  };
  std::set<std::string> topics;
  for (const auto& info : context().topics().topic_info()) topics.insert(info.topic + ":" + info.type);
  const auto nodes = context().node_names();
  out << "\n## SRF graph (available now)\nnodes: " << join(std::set<std::string>(nodes.begin(), nodes.end()))
      << "\nactions: " << join(actions) << "\nservices: " << join(services) << "\ntopics: " << join(topics) << "\n";
  return out.str();
}

std::string Llm::parse(const std::string& text) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (skills_.as_array().empty()) return failure("coordinator 스킬 목록(coordinator/skills)을 아직 못 받았다");
  }
  std::string image_b64;
  if (include_image_) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (image_seen_ && (image_.encoding == "jpeg" || image_.encoding == "jpg" || image_.encoding == "png") &&
        !image_.data.empty()) {
      image_b64 = srf::base64::encode(image_.data);
    }
  }
  const OllamaReply reply = client_->chat(system_prompt(), text, schema().dump(), image_b64);
  if (!reply.ok) return failure("LLM: " + reply.error);
  auto plan = llm::parse_plan(reply.content);
  if (!plan) return failure("LLM 응답이 계획 JSON 이 아니다: " + reply.content.substr(0, 160));
  // 스키마 밖 스킬은 받지 않는다
  bool known = (*plan)["intent"].as_string() == "unsupported";
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& skill : skills_.as_array()) known = known || skill["name"].as_string() == (*plan)["intent"].as_string();
  }
  if (!known) return failure("모르는 스킬: " + (*plan)["intent"].as_string());
  srf::Json out = srf::Json::object();
  out["ok"] = true;
  out["source"] = "llm";
  out["model"] = model_;
  out["plan"] = *plan;
  return out.dump();
}

}  // namespace srf_recycling_ws
