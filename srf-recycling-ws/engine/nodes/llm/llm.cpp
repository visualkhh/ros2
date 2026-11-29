#include "llm.hpp"

#include "../ai_context/ai_prompt.hpp"

#include <set>
#include <sstream>
#include <utility>

#ifdef SRF_RECYCLING_WS_HAS_OPENCV
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#endif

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

// 카메라 프레임 → Ollama images[] 용 base64. 실기는 JPEG, 시뮬레이터는 RGB8 이라
//   OpenCV 가 있으면 JPEG 로 바꿔 보낸다 (없으면 JPEG/PNG 만 그대로).
std::string encode_image(const srf::msgs::Image& image) {
  if (image.data.empty()) return {};
  if (image.encoding == "jpeg" || image.encoding == "jpg" || image.encoding == "png") {
    return srf::base64::encode(image.data);
  }
#ifdef SRF_RECYCLING_WS_HAS_OPENCV
  if (image.encoding == "rgb8" && image.width > 0 && image.height > 0) {
    try {
      const std::uint32_t step = image.step > 0 ? image.step : image.width * 3;
      cv::Mat rgb(static_cast<int>(image.height), static_cast<int>(image.width), CV_8UC3,
                  const_cast<std::uint8_t*>(image.data.data()), static_cast<std::size_t>(step));
      std::vector<uchar> jpeg;
      if (cv::imencode(".jpg", rgb, jpeg, {cv::IMWRITE_JPEG_QUALITY, 85})) {
        return srf::base64::encode(jpeg.data(), jpeg.size());
      }
    } catch (const std::exception&) {
    }
  }
#endif
  return {};
}

constexpr const char* kRole =
    R"(You are the task planner of a mobile manipulator robot running SRF (a ROS 2-like framework):
TurtleBot3 Waffle Pi base + OpenMANIPULATOR-X arm + Intel RealSense D435 camera, working in a recycling facility.
The user speaks Korean or English. Choose exactly ONE skill from the skill list that does what the user wants,
and fill its arguments. If nothing fits, the request is unsafe, or it is impossible from the current robot state,
return intent "unsupported" with a short reason. Never invent skills, places or arguments that are not listed.
Rules:
1. A condition "~면" (if/when something happens, e.g. 통이 꽉 차면) is NOT a time. "통이 꽉 차면 치워 달라고 요청해"
   = sort with when_bin_full=request_empty.
2. A clock/calendar time (N분 뒤에, N시에, 매일, 매주, 평일, N분마다) → schedule_add. task = the rest of the sentence as a
   natural Korean command (e.g. "작업 매트로 가"), never skill syntax.
3. Two or more actions in a row (A 하고 B, A 다 하고 B, A 끝나면 B) → sequence.
4. Questions the camera cannot answer (weather, news, time of day) → unsupported.
Only facts in the context below are true: places = "Known places", objects = "Objects seen by the camera".
If the user names a place or object that is not there, return "unsupported" and say it is not known.
go_to needs a name from the known places list; remember_place and save_map take the NEW name the user said
(never copy a known place name for them). Follow the examples: they show the exact JSON for typical requests.
Example of something no skill does: "오늘 날씨 어때?" -> {"intent":"unsupported","reason":"날씨는 알 수 없어요"}
Reply with the JSON object only.)";

// 자유 질문용. 스키마 없이 카메라 프레임을 그대로 보고 답한다.
constexpr const char* kQaRole =
    "너는 로봇의 카메라 화면을 보는 도우미다. 이미지에서 실제로 보이는 것만 한국어로 간단히 답한다. "
    "보이지 않거나 확실하지 않으면 모른다고 한다. 추측하거나 일반 상식을 섞지 않는다. 두세 문장 이내.";

}  // namespace

Llm::Llm(srf::Context& context, std::string url, std::string model, double timeout_s, std::string camera_topic,
         bool include_image)
    : Node(context, "llm"),
      client_(std::make_unique<OllamaClient>(std::move(url), model, timeout_s)),
      model_(model),
      camera_topic_(std::move(camera_topic)),
      include_image_(include_image) {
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
  if (include_image_) {
    image_subscription_ = subscribe<srf::msgs::Image>(
        camera_topic_, [this](const srf::msgs::Image& m) {
          std::lock_guard<std::mutex> lock(mutex_);
          image_ = m;
          image_seen_ = true;
        }, srf::QOS_SENSOR_DATA);
  }
  server_ = std::make_unique<Server>(context, "llm/parse", [this](auto& handle) {
    const std::string text = srf::strings::trim(handle.goal().data);
    if (text.empty()) return srf::msgs::String{failure("빈 명령")};
    handle.publish_feedback(srf::msgs::String{R"({"stage":"thinking"})"});
    std::string reply = parse(text);
    if (handle.is_cancel_requested()) reply = failure("취소");
    return srf::msgs::String{reply};
  });
  ask_server_ = std::make_unique<Server>(context, "llm/ask", [this](auto& handle) {
    const std::string question = srf::strings::trim(handle.goal().data);
    if (question.empty()) return srf::msgs::String{failure("빈 질문")};
    handle.publish_feedback(srf::msgs::String{R"({"stage":"seeing"})"});
    std::string reply = answer_question(question);
    if (handle.is_cancel_requested()) reply = failure("취소");
    return srf::msgs::String{reply};
  });
  logger().info("Llm: ready (action=llm/parse|llm/ask, model=%s) — 규칙 없이 LLM 만", model_.c_str());
}

Llm::~Llm() {
  ask_server_.reset();
  server_.reset();
  shutdown();
}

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
  srf::Json sequence_args;  // sequence 의 steps = 다른 스킬 객체들의 배열 (중첩 sequence 없음)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& skill : skills_.as_array()) {
      if (skill["name"].as_string() == "sequence") {
        sequence_args = skill["args"];
        continue;
      }
      any.push(object(skill["name"].as_string(), skill["args"]));
    }
  }
  if (sequence_args.is_object()) {
    srf::Json sequence = object("sequence", sequence_args);
    sequence["properties"]["steps"]["items"]["anyOf"] = any;
    sequence["properties"]["steps"]["minItems"] = 2;
    any.push(std::move(sequence));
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
    robot = robot_context_;
  }
  // 로봇이 지금 아는 것 (지도·장소·물체·작업·TF·센서) — LLM·VLM·VLA 공통 (ai_context)
  out << "\n" << context_prompt(srf::Json::parse(robot).value_or(srf::Json()));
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
    if (image_seen_) image_b64 = encode_image(image_);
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

std::string Llm::answer_question(const std::string& question) {
  std::string image_b64;
  if (include_image_) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (image_seen_) image_b64 = encode_image(image_);
  }
  if (image_b64.empty()) return failure("카메라 프레임이 아직 없다");
  const OllamaReply reply = client_->chat(kQaRole, question, "", image_b64);
  if (!reply.ok) return failure("LLM: " + reply.error);
  const std::string answer = srf::strings::trim(reply.content);
  if (answer.empty()) return failure("빈 답");
  srf::Json out = srf::Json::object();
  out["ok"] = true;
  out["answer"] = answer;
  return out.dump();
}

}  // namespace srf_recycling_ws
