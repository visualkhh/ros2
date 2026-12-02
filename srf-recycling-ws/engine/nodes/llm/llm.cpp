#include "llm.hpp"

#include <sstream>
#include <utility>

#ifdef SRF_RECYCLING_WS_HAS_OPENCV
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#endif

#include "../ai/vocabulary.hpp"
#include "../ai_context/ai_prompt.hpp"
#include "srf/util/base64.hpp"
#include "srf/util/http.hpp"
#include "srf/util/strings.hpp"

namespace srf_recycling_ws {

namespace {

std::string failure(const std::string& error) {
  srf::Json out = srf::Json::object();
  out["ok"] = false;
  out["error"] = error;
  return out.dump();
}

// 카메라 프레임 → Ollama images[] 용 base64. JPEG/PNG 는 그대로, RGB8 은 OpenCV 가 있으면 JPEG 로.
std::string encode_image(const srf::msgs::Image& image) {
  if (image.data.empty()) return {};
  if (image.encoding == "jpeg" || image.encoding == "jpg" || image.encoding == "png") return srf::base64::encode(image.data);
#ifdef SRF_RECYCLING_WS_HAS_OPENCV
  if (image.encoding == "rgb8" && image.width > 0 && image.height > 0) {
    try {
      const std::uint32_t step = image.step > 0 ? image.step : image.width * 3;
      cv::Mat rgb(static_cast<int>(image.height), static_cast<int>(image.width), CV_8UC3,
                  const_cast<std::uint8_t*>(image.data.data()), static_cast<std::size_t>(step));
      cv::Mat bgr;
      cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
      std::vector<uchar> jpeg;
      if (cv::imencode(".jpg", bgr, jpeg, {cv::IMWRITE_JPEG_QUALITY, 85})) return srf::base64::encode(jpeg.data(), jpeg.size());
    } catch (const std::exception&) {
    }
  }
#endif
  return {};
}

constexpr const char* kRole =
    R"(You are the task planner of a mobile manipulator robot (TurtleBot3 Waffle Pi base + OpenMANIPULATOR-X arm +
RealSense D435 + Raspberry Pi cameras) working in a small closed recycling-sorting maze (no workers, no call panel). The user speaks Korean or English.
Turn the user's request into an ordered list of tasks from the task list below. Fill each task's arguments.
- Use as few tasks as possible. Several tasks only when the user asks for several things in order.
- "vision" tasks (sort) are carried out step by step by a vision model; just name them.
- A condition "~면" (if/when something happens, e.g. 통이 꽉 차면) is not a time: sort when_bin_full=request_empty.
- A clock time (N분 뒤에, N시에, 매일, 매주, 평일, N분마다) → schedule_add; command = the rest as a natural Korean sentence.
- Questions, greetings, and anything no task can do → reply with a short answer in the user's language.
  Questions about what the robot sees: look at the attached camera image and "Objects seen by the camera" NOW and
  describe only what is really there. Never repeat an earlier answer from the recent jobs list.
- Only facts in the context are true: places = "Known places". go_to needs a known place name;
  remember_place and save_map take the NEW name the user said.
Reply with the JSON object only.)";

}  // namespace

std::string plan_system_prompt(const srf::Json& robot_context) {
  std::ostringstream out;
  out << kRole << "\n\n## Tasks\n";
  for (const auto& task : ai::task_vocabulary().as_array()) {
    if (task["name"].as_string() == "press") continue;  // 이 미로에는 호출 버튼·작업자가 없다 (press 는 계획에 쓰지 않는다)
    out << "- " << task["name"].as_string() << " [" << task["kind"].as_string() << "]: " << task["description"].as_string();
    if (!task["args"].as_object().empty()) out << " args=" << task["args"].dump();
    out << "\n";
    for (const auto& e : task["examples"].as_array()) {
      out << "    \"" << e["say"].as_string() << "\" -> {\"tasks\":" << e["tasks"].dump() << "}\n";
    }
  }
  out << "\n" << context_prompt(robot_context);
  return out.str();
}

std::string plan_user_message(const srf::Json& goal) {
  std::ostringstream out;
  const auto& history = goal["history"].as_array();
  if (!history.empty()) {
    out << "Recent jobs (oldest first):\n";
    for (const auto& job : history) {
      out << "- \"" << job["text"].as_string() << "\" → " << job["state"].as_string();
      for (const auto& t : job["tasks"].as_array()) {
        out << " | " << t["task"].as_string() << " " << t["state"].as_string();
        if (!t["error"].as_string().empty()) out << " (" << t["error"].as_string() << ")";
      }
      out << "\n";
    }
    out << "\n";
  }
  if (goal["progress"].is_object()) {  // 다시 계획 (task 가 실패했다)
    const auto& p = goal["progress"];
    out << "This job is being re-planned because a task failed.\n";
    out << "Done:";
    if (p["done"].as_array().empty()) out << " nothing";
    for (const auto& d : p["done"].as_array()) out << " [" << d.as_string() << "]";
    const std::string why = p["failed"]["error"].as_string();
    out << "\nFAILED: " << p["failed"]["task"].dump() << " because: " << why << "\n";
    // 실패 이유별로 할 일을 분명히 (작은 모델은 같은 task 를 되풀이하기 쉽다)
    if (why.find("bin_full") != std::string::npos) {
      out << "The bin is FULL. Sorting again will fail again. Only reply to tell the user the bin is full.\n";
    } else if (why.find("absent") != std::string::npos) {
      out << "Nothing to pick is left (or it is not visible from here). Reply to tell the user, or sort once more only if the robot has moved.\n";
    }
    if (!p["failed"]["steps"].as_array().empty()) {
      out << "Steps tried:";
      for (const auto& s : p["failed"]["steps"].as_array()) out << " [" << s.as_string() << "]";
      out << "\n";
    }
    out << "Not started: " << p["remaining"].dump() << "\n";
    out << "Give the tasks to run from now on: retry differently, do something else first, skip what is impossible, "
           "or only reply to tell the user what is wrong. Examples:\n"
           "  bin_full → {\"tasks\":[{\"task\":\"reply\",\"text\":\"<the bin is full, in Korean>\"}]}\n"
           "  absent (nothing to pick) → {\"tasks\":[{\"task\":\"reply\",\"text\":\"<nothing left to pick, in Korean>\"}]}\n"
           "  navigate_failed / unreachable / ambiguous → {\"tasks\":[{\"task\":\"reply\",\"text\":\"<what is wrong, in Korean>\"}]}\n\n";
  }
  if (goal.contains("rejected")) {
    out << "Your previous answer " << goal["rejected"]["tasks"].dump() << " was rejected: "
        << goal["rejected"]["reason"].as_string() << ". Answer again.\n\n";
  }
  out << "User: " << goal["text"].as_string();
  return out.str();
}

bool replan_allowed(const std::string& name) {
  // 다시 계획할 때는 지금 일을 마치거나 알리는 것만 — 스케줄·지도·장소 기억·탐사·춤은 실패를 고치는 일이 아니다
  return name.rfind("schedule_", 0) != 0 && name != "save_map" && name != "remember_place" && name != "explore" &&
         name != "dance";
}

srf::Json plan_schema(bool replan) {
  srf::Json any = srf::Json::array();
  for (const auto& task : ai::task_vocabulary().as_array()) {
    if (replan && !replan_allowed(task["name"].as_string())) continue;
    // 키 순서 = 생성 순서: task 이름을 먼저 고르고, 그 task 의 인자
    srf::Json properties = srf::Json::object();
    srf::Json required = srf::Json::array();
    properties["task"]["type"] = "string";
    properties["task"]["enum"].push(task["name"]);
    required.push("task");
    for (const auto& [key, arg] : task["args"].as_object()) {
      srf::Json property = srf::Json::object();
      property["type"] = arg["type"].as_string("string");
      if (arg.contains("enum")) property["enum"] = arg["enum"];
      properties[key] = std::move(property);
      if (arg["required"].as_bool()) required.push(key);
    }
    srf::Json object = srf::Json::object();
    object["type"] = "object";
    object["properties"] = std::move(properties);
    object["required"] = std::move(required);
    any.push(std::move(object));
  }
  srf::Json out = srf::Json::object();
  out["type"] = "object";
  out["properties"]["tasks"]["type"] = "array";
  out["properties"]["tasks"]["minItems"] = 1;
  out["properties"]["tasks"]["items"]["anyOf"] = std::move(any);
  out["required"].push("tasks");
  return out;
}

srf::Json plan_result(const std::string& content) {
  srf::Json out = srf::Json::object();
  const auto doc = srf::Json::parse(strip_code_fence(content));
  const srf::Json tasks = !doc ? srf::Json() : doc->is_array() ? *doc : (*doc)["tasks"];
  if (!tasks.is_array() || tasks.as_array().empty()) {
    out["ok"] = false;
    out["error"] = "LLM 답에 tasks 가 없다: " + content.substr(0, 160);
    return out;
  }
  out["ok"] = true;
  out["tasks"] = tasks;  // 어휘 검사는 coordinator 가 한다 (틀리면 이유를 붙여 다시 묻는다)
  return out;
}

Llm::Llm(srf::Context& context, std::string url, double timeout_s, std::string camera_topic, bool include_image)
    : Node(context, "llm"),
      client_(std::make_unique<OllamaClient>(std::move(url), timeout_s)),
      camera_topic_(std::move(camera_topic)),
      include_image_(include_image) {
  context_subscription_ = subscribe<srf::msgs::String>("robot_context", [this](const srf::msgs::String& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    robot_context_ = m.data;
  });
  if (include_image_) {
    image_subscription_ = subscribe<srf::msgs::Image>(camera_topic_, [this](const srf::msgs::Image& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      image_ = m;
      image_seen_ = true;
    }, srf::QOS_SENSOR_DATA);
  }
  server_ = std::make_unique<Server>(context, "llm/plan", [this](auto& handle) {
    const auto goal = srf::Json::parse(handle.goal().data);
    if (!goal || srf::strings::trim((*goal)["text"].as_string()).empty()) return srf::msgs::String{failure("빈 명령")};
    handle.publish_feedback(srf::msgs::String{R"({"stage":"thinking"})"});
    std::string reply = plan(*goal);
    if (handle.is_cancel_requested()) reply = failure("취소");
    return srf::msgs::String{reply};
  });
  create_service<srf::msgs::String, srf::msgs::String>("llm/models", [this](const srf::msgs::String&) {
    const auto response = srf::http::get(client_->base_url() + "/models", client_->timeout());
    return srf::msgs::String{response.ok ? response.body : failure(response.error.empty() ? "http " + std::to_string(response.status) : response.error)};
  });
  create_service<srf::msgs::String, srf::msgs::String>("llm/model", [this](const srf::msgs::String& request) {
    srf::Json body = srf::Json::parse(request.data).value_or(srf::Json::object());
    if (!body.contains("name")) body["name"] = request.data;
    const auto response = srf::http::post_json(client_->base_url() + "/model", body.dump(), client_->timeout());
    return srf::msgs::String{response.ok ? response.body : failure(response.error.empty() ? "http " + std::to_string(response.status) : response.error)};
  });
  logger().info("Llm: ready (action=llm/plan, service=llm/models|llm/model, gateway=%s)", client_->base_url().c_str());
}

Llm::~Llm() {
  server_.reset();
  shutdown();
}

std::string Llm::plan(const srf::Json& goal) {
  std::string context, image_b64;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    context = robot_context_;
    if (include_image_ && image_seen_) image_b64 = encode_image(image_);
  }
  const bool replan = goal["progress"].is_object();
  const OllamaReply reply = client_->chat(plan_system_prompt(srf::Json::parse(context).value_or(srf::Json())),
                                          plan_user_message(goal), plan_schema(replan).dump(), image_b64);
  if (!reply.ok) return failure("LLM: " + reply.error);
  srf::Json out = plan_result(reply.content);
  out["model"] = reply.model;
  return out.dump();
}

}  // namespace srf_recycling_ws
