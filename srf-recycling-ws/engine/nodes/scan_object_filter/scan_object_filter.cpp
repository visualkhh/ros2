#include "scan_object_filter.hpp"

#include <cmath>
#include <limits>

#include "srf/nodes/map/map_marker.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

ScanObjectFilter::ScanObjectFilter(srf::Context& context, std::map<std::string, srf::ParamValue> parameters)
    : Node(context, "scan_object_filter", std::move(parameters)),
      scan_out_(declare_parameter<std::string>("scan_out", "scan_localcostmap")),
      map_frame_(declare_parameter<std::string>("map_frame", "map")),
      clear_radius_(declare_parameter<double>("clear_radius", 0.15, [](double v) { return v > 0.0; })) {
  const std::string scan_in = declare_parameter<std::string>("scan_in", "scan").value();
  const std::string markers_topic = declare_parameter<std::string>("markers_topic", "recycle/memory").value();
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>(
      markers_topic, [this](const srf::msgs::MapMarkers& m) { on_markers(m); }, srf::QOS_LATCHED);
  scan_subscription_ = subscribe<srf::msgs::LaserScan>(
      scan_in, [this](const srf::msgs::LaserScan& s) { on_scan(s); }, srf::QOS_SENSOR_DATA);
  logger().info("ScanObjectFilter: %s → %s (%s 의 물체 둘레 점을 지운다)", scan_in.c_str(), scan_out_.value().c_str(), markers_topic.c_str());
}

void ScanObjectFilter::on_markers(const srf::msgs::MapMarkers& markers) {
  std::vector<Target> targets;
  for (const auto& marker : markers.markers) {
    if (marker.kind != "dynamic") continue;
    Target t{marker.pose.position.x, marker.pose.position.y, clear_radius_.value()};
    if (const auto r = srf::nodes::marker_property_number(marker.properties, "radius")) t.radius = *r;
    targets.push_back(t);
  }
  std::lock_guard<std::mutex> lock(mutex_);
  targets_ = std::move(targets);
}

srf::msgs::LaserScan ScanObjectFilter::filtered(const srf::msgs::LaserScan& scan, const srf::msgs::Transform& map_from_scan,
                                                   const std::vector<Target>& targets) {
  srf::msgs::LaserScan out = scan;
  if (targets.empty()) return out;
  for (std::size_t i = 0; i < out.ranges.size(); ++i) {
    const double r = out.ranges[i];
    if (!std::isfinite(r) || r < out.range_min || r > out.range_max) continue;
    const double a = out.angle_min + static_cast<double>(i) * out.angle_increment;
    const auto p = srf::tfmath::apply(map_from_scan, srf::msgs::Vector3{r * std::cos(a), r * std::sin(a), 0.0});
    for (const auto& t : targets) {
      const double dx = p.x - t.x, dy = p.y - t.y;
      if (dx * dx + dy * dy <= t.radius * t.radius) {
        out.ranges[i] = std::numeric_limits<float>::infinity();  // 범위 밖 = 맺히지 않음
        break;
      }
    }
  }
  return out;
}

void ScanObjectFilter::on_scan(const srf::msgs::LaserScan& scan) {
  std::vector<Target> targets;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    targets = targets_;
  }
  if (targets.empty()) {
    publish<srf::msgs::LaserScan>(scan_out_.value(), scan, srf::QOS_SENSOR_DATA);
    return;
  }
  try {
    // 스캔을 찍은 때의 TF 로 (움직이는 동안 점이 틀어지지 않게). 없으면 최신
    const auto t = tf_buffer_.lookup_transform(map_frame_.value(), scan.header.frame_id,
                                               scan.header.stamp > 0.0 ? std::optional<double>(scan.header.stamp) : std::nullopt, 0.05);
    publish<srf::msgs::LaserScan>(scan_out_.value(), filtered(scan, t.transform, targets), srf::QOS_SENSOR_DATA);
  } catch (const std::exception&) {
    publish<srf::msgs::LaserScan>(scan_out_.value(), scan, srf::QOS_SENSOR_DATA);  // map TF 가 없다: 지우지 않는다 (전부 장애물)
  }
}

}  // namespace srf_recycling_ws
