#include "vlm_node.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/qos.hpp"

#include "srf/util/base64.hpp"
#include "srf/util/http.hpp"
#include "srf/util/json.hpp"

namespace srf_default_ws {

namespace {

// sidecar /query 요청 본문
std::string query_body(const srf::msgs::Image& image, const std::string& question, const std::string& context) {
  srf::Json body = srf::Json::object();
  body["image_b64"] = srf::base64::encode(image.data);
  body["encoding"] = image.encoding;
  body["width"] = static_cast<std::int64_t>(image.width);
  body["height"] = static_cast<std::int64_t>(image.height);
  body["question"] = question;
  if (!context.empty()) body["context"] = context;
  return body.dump();
}

}  // namespace

VlmNode::VlmNode(srf::Context& context, std::string url, std::string camera_topic,
                 double timeout_s)
    : Node(context, "vlm"),
      url_(std::move(url)),
      camera_topic_(std::move(camera_topic)),
      timeout_s_(timeout_s > 0.0 ? timeout_s : 60.0) {
  context_subscription_ = subscribe<srf::msgs::String>(
      "robot_context", [this](const srf::msgs::String& message) {
        std::lock_guard<std::mutex> lock(context_mutex_);
        robot_context_ = message.data;
      });
  camera_subscription_ = subscribe<srf::msgs::Image>(
      camera_topic_, [this](const srf::msgs::Image& message) {
        std::lock_guard<std::mutex> lock(image_mutex_);
        image_ = message;
        image_seen_ = true;
      });
  create_service<srf::msgs::String, srf::msgs::String>(
      "vlm/query", [this](const srf::msgs::String& request) {
        return handle_query(request);
      });
  logger().info("VlmNode: ready service=vlm/query sidecar=%s", url_.c_str());
}

srf::msgs::String VlmNode::handle_query(const srf::msgs::String& request) {
  const auto publish_status = [this](const std::string& stage, const std::string& key, const std::string& value) {
    srf::Json status = srf::Json::object();
    status["stage"] = stage;
    if (!key.empty()) status[key] = value;
    publish<srf::msgs::String>("vlm/status", srf::msgs::String{status.dump()}, srf::QOS_DEFAULT);
  };
  const auto doc = srf::Json::parse(request.data);
  std::string question = doc ? (*doc)["question"].as_string() : request.data;
  if (question.empty()) question = "What do you see?";
  srf::msgs::Image image;
  {
    std::lock_guard<std::mutex> lock(image_mutex_);
    if (!image_seen_) {
      publish_status("error", "error", "카메라 프레임이 없다");
      return srf::msgs::String{"VLM 오류: 카메라 프레임이 없다"};
    }
    image = image_;
  }
  std::string robot_context;
  {
    std::lock_guard<std::mutex> lock(context_mutex_);
    robot_context = robot_context_;
  }
  publish_status("querying", "question", question);
  const srf::http::Response response = srf::http::post_json(url_, query_body(image, question, robot_context), timeout_s_);
  if (!response.ok) {
    publish_status("error", "error", response.error);
    return srf::msgs::String{"VLM 오류: " + response.error};
  }
  const auto reply = srf::Json::parse(response.body);
  if (!reply || !(*reply)["answer"].is_string()) {
    publish_status("error", "error", "응답 파싱 실패");
    return srf::msgs::String{"VLM 오류: 응답 파싱 실패"};
  }
  const std::string answer = (*reply)["answer"].as_string();
  publish_status("done", "answer", answer);
  return srf::msgs::String{answer};
}

}  // namespace srf_default_ws
