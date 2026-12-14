#include "nodes/detect/depth_processor.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>

namespace srf_recycling_ws {

DepthProcessor::DepthProcessor(srf::Context& context, Options options) : Node(context, "depth_processor"), options_(std::move(options)) {
  if (!options_.ignore_path.empty()) {  // 검출기와 같은 거르기 파일 (depth: gripper_mask · body · floor_fit)
    std::ifstream in(options_.ignore_path);
    std::stringstream text;
    text << in.rdbuf();
    if (const auto json = in ? srf::Json::parse(text.str()) : std::nullopt) ignore_ = detector::DetectIgnore::from_file(*json);
    else logger().warn("DepthProcessor: %s 를 못 읽었다 — 거르지 않는다", options_.ignore_path.c_str());
  }
  if (!options_.gripper_mask_path.empty()) gripper_mask_ = detector::GripperMask(options_.gripper_mask_path);
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  tf_broadcaster_ = std::make_unique<srf::TransformBroadcaster>(*this);
  color_subscription_ = subscribe<srf::msgs::Image>(options_.color_topic, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    color_ = m;
  }, srf::QOS_SENSOR_DATA);
  depth_subscription_ = subscribe<srf::msgs::Image>(options_.depth_topic, [this](const srf::msgs::Image& m) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      depth_ = m;
    }
    cv_.notify_one();
  }, srf::QOS_SENSOR_DATA);
  create_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("depth_processor/set_floor_fit", [this](const srf::msgs::SetBoolRequest& r) {
    floor_fit_override_ = r.data ? 1 : 0;
    logger().info("DepthProcessor: [바닥 맞춤] %s (viz)", r.data ? "켬" : "끔");
    return srf::msgs::SetBoolResponse{true, r.data ? "바닥 맞춤 켬" : "바닥 맞춤 끔"};
  });
  worker_ = std::thread([this] { loop(); });
  logger().info("DepthProcessor: ready (%s → %s, TF %s, 바닥 맞춤 %s)", options_.depth_topic.c_str(), kTopic, kFrame, ignore_.depth.floor_fit ? "켬" : "끔");
}

DepthProcessor::~DepthProcessor() {
  closing_ = true;
  cv_.notify_all();
  if (worker_.joinable()) worker_.join();
}

void DepthProcessor::loop() {
  double last = -1.0;
  while (!closing_.load()) {
    detector::Frame frame;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_for(lock, std::chrono::milliseconds(200), [&] { return closing_.load() || (depth_ && depth_->header.stamp > last && color_); });
      if (closing_.load() || !depth_ || depth_->header.stamp <= last || !color_) continue;
      frame.depth = *depth_;
      frame.color = *color_;  // 크기만 쓴다 (정렬 대상)
      last = depth_->header.stamp;
    }
    const double stamp = frame.depth.header.stamp;
    frame.model = options_.camera;
    double grip = 0.0;
    try {
      frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.color_frame, stamp).transform;
      frame.base_from_depth = tf_buffer_.lookup_transform("base_link", options_.depth_frame, stamp).transform;
      grip = tf_buffer_.lookup_transform("link5", "gripper_left_link", stamp).transform.translation.y - 0.021;
    } catch (const std::exception&) {
      continue;  // 그 시각 TF 가 아직 없다
    }
    const auto& cfg = ignore_.depth;
    const std::vector<detector::Polygon> mask = cfg.gripper_mask && !gripper_mask_.empty() ? gripper_mask_.depth_at(grip) : std::vector<detector::Polygon>{};
    const int over = floor_fit_override_.load();
    const bool fit_on = over < 0 ? cfg.floor_fit : over > 0;
    const auto out = detector::process_depth(frame, mask, {cfg.body_x_min, cfg.body_x_max, cfg.body_y_abs}, fit_on);
    if (!out) continue;
    srf::msgs::Image image;
    image.header.stamp = stamp;
    image.header.frame_id = kFrame;
    image.width = static_cast<std::uint32_t>(out->width), image.height = static_cast<std::uint32_t>(out->height);
    image.encoding = "16UC1";
    image.step = image.width * 2;
    image.data.resize(out->mm.size() * 2);
    std::memcpy(image.data.data(), out->mm.data(), image.data.size());
    srf::msgs::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = "base_link";
    tf.child_frame_id = kFrame;
    tf.transform = out->base_from_color;
    tf_broadcaster_->send_transform(tf);  // 영상보다 먼저 — 받는 쪽이 영상 시각 TF 를 찾는다
    publish<srf::msgs::Image>(kTopic, image, srf::QOS_SENSOR_DATA);
    srf::Json pose = srf::Json::object();
    pose["stamp"] = stamp;
    pose["frame"] = kFrame;
    pose["floor_fit"] = fit_on;
    pose["fitted"] = out->fitted;
    pose["angle_deg"] = std::round(out->angle_deg * 100.0) / 100.0;
    pose["dz_cm"] = std::round(out->dz_m * 1000.0) / 10.0;
    const auto& t = out->base_from_color.translation;
    const auto& q = out->base_from_color.rotation;
    srf::Json bfc = srf::Json::object();
    bfc["t"] = srf::Json::array();
    for (const double v : {t.x, t.y, t.z}) bfc["t"].push(v);
    bfc["q"] = srf::Json::array();
    for (const double v : {q.x, q.y, q.z, q.w}) bfc["q"].push(v);
    pose["base_from_camera"] = std::move(bfc);
    publish<srf::msgs::String>(kPoseTopic, srf::msgs::String{pose.dump()});
    if (stamp - logged_ > 5.0) {  // 5 s 마다 — 실기에서 잘 맞고 있나
      logged_ = stamp;
      if (!fit_on) logger().info("DepthProcessor: [바닥 맞춤] 꺼짐");
      else if (out->fitted) logger().info("DepthProcessor: [바닥 맞춤] %.2f° · %+.1f cm 고쳤다", out->angle_deg, out->dz_m * 100.0);
      else logger().info("DepthProcessor: [바닥 맞춤] 안 맞췄다 (바닥 점이 모자라거나 5° · 4 cm 넘는다 — 모델 자세 그대로)");
    }
  }
}

}  // namespace srf_recycling_ws
