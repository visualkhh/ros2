#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "nodes/mission/mission_manager.hpp"
#include "srf/action.hpp"
#include "srf/app.hpp"
#include "srf/tf/math.hpp"
#include "srf/msgs.hpp"
#include "srf/msgs/moveit_msgs.hpp"
#include "srf/viz_web/viz_web.hpp"
#include "srf/viz_web/viz_web_cli.hpp"
#include "srf/viz_web/viz_web_plugins.hpp"

#ifndef SRF_RECYCLING_WS_VIZ_WEB_ROOT
#define SRF_RECYCLING_WS_VIZ_WEB_ROOT "viz/web/www"
#endif

namespace {

using MoveClient = srf::ActionClient<srf::msgs::moveit::MoveGroupGoal,
                                       srf::msgs::moveit::MoveGroupFeedback,
                                       srf::msgs::moveit::MoveGroupResult>;
using MoveHandle = srf::ClientGoalHandle<srf::msgs::moveit::MoveGroupGoal,
                                           srf::msgs::moveit::MoveGroupFeedback,
                                           srf::msgs::moveit::MoveGroupResult>;

struct MoveState {
  explicit MoveState(srf::Context& context)
      : client(std::make_shared<MoveClient>(context, srf::msgs::moveit::MOVE_ACTION)) {}
  std::shared_ptr<MoveClient> client;
  std::shared_ptr<MoveHandle> handle;
  bool active = false;
  std::chrono::steady_clock::time_point active_since;
  std::mutex mutex;
};

void register_move_rpc(srf::viz_web::WebRpc& rpc, srf::Context& context) {
  auto state = std::make_shared<MoveState>(context);
  rpc.add("moveit/send_goal",
          [state, &context](const srf::Json& params,
                            const srf::viz_web::WebRpc::Notify& notify) {
            std::lock_guard<std::mutex> lock(state->mutex);
            // result 이벤트가 늦게 와도 다음 요청에서 상태를 정리한다.
            if (state->active &&
                (!state->handle || state->handle->status() != srf::GoalStatus::Accepted ||
                 std::chrono::steady_clock::now() - state->active_since >
                     std::chrono::seconds(60))) {
              state->active = false;
            }
            if (state->active) {
              srf::Json result = srf::Json::object();
              result["accepted"] = false;
              result["error"] = "busy";
              return result;
            }
            srf::msgs::moveit::MoveGroupGoal goal;
            goal.preset = params["preset"].as_string();
            goal.plan_only = params["plan_only"].as_bool(false);
            goal.cartesian = params["cartesian"].as_bool(true);
            const double grip_mm = params["grip"].as_double(-1.0);
            goal.grip = grip_mm < 0.0 ? -1.0 : grip_mm / 1000.0;
            goal.speed = params["speed"].as_double(1.0);
            goal.planner_id = params["planner_id"].as_string();
            goal.controller = params["controller"].as_string();
            if (goal.preset.empty()) {
              const double x = params["x"].as_double();
              const double y = params["y"].as_double();
              const double z = params["z"].as_double(0.32);
              const double pitch = params["pitch"].as_double() * 3.14159265358979323846 / 180.0;
              // joint1 축은 base_link 기준 x=-0.08. (URDF base_fixed + joint1 origin)
              const double yaw = std::atan2(y, x + 0.08);
              goal.target_pose.header = srf::msgs::Header{context.now(), "base_link"};
              goal.target_pose.pose.position = {x, y, z};
              goal.target_pose.pose.orientation = srf::tfmath::from_rpy(0.0, pitch, yaw);
            }
            state->handle = state->client->send_goal(
                goal, [notify](const srf::msgs::moveit::MoveGroupFeedback& feedback) {
                  srf::Json event = srf::Json::object();
                  event["progress"] = feedback.progress;
                  event["state"] = feedback.state;
                  notify("moveit/feedback", event);
                });
            srf::Json result = srf::Json::object();
            result["goal_id"] = state->handle->goal_id();
            result["accepted"] = state->handle->status() != srf::GoalStatus::Rejected;
            state->active = state->handle->status() == srf::GoalStatus::Accepted;
            state->active_since = std::chrono::steady_clock::now();
            return result;
          });

  rpc.add("moveit/cancel",
          [state](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
            std::lock_guard<std::mutex> lock(state->mutex);
            std::string goal_id = params["goal_id"].as_string();
            if (goal_id.empty() && state->handle) {
              goal_id = state->handle->goal_id();
            }
            srf::Json result = srf::Json::object();
            result["ok"] = !goal_id.empty() && state->client->cancel(goal_id);
            if (result["ok"].as_bool()) {
              state->active = false;
            }
            return result;
          });

  rpc.add("moveit/scrub",
          [&context](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
            const auto response = context.services().call<srf::msgs::String, srf::msgs::Bool>(
                "move_group/scrub",
                srf::msgs::String{std::to_string(params["index"].as_int())});
            srf::Json result = srf::Json::object();
            result["ok"] = response.data;
            return result;
          });
}

void register_arm_rpc(srf::viz_web::WebRpc& rpc, srf::Context& context) {
  rpc.add("arm/set_torque",
          [&context](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
            const auto response = context.services().call<srf::msgs::SetBoolRequest,
                                                          srf::msgs::SetBoolResponse>(
                "arm/set_torque", srf::msgs::SetBoolRequest{params["on"].as_bool()});
            srf::Json result = srf::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("arm/set_torque_joints",  // {mask: "1,0,,1,"} — joint1~4 · 그리퍼 (1 켬 · 0 끔 · 빈칸 그대로)
          [&context](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
            const auto response = context.services().call<srf::msgs::String, srf::msgs::TriggerResponse>(
                "arm/set_torque_joints", srf::msgs::String{params["mask"].as_string()});
            srf::Json result = srf::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("arm/stop",
          [&context](const srf::Json&, const srf::viz_web::WebRpc::Notify&) {
            const auto response = context.services().call<srf::msgs::TriggerRequest,
                                                          srf::msgs::TriggerResponse>(
                "arm/stop", srf::msgs::TriggerRequest{});
            srf::Json result = srf::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("arm/reset",
          [&context](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
            const auto response = context.services().call<srf::msgs::ArmResetRequest,
                                                          srf::msgs::ArmResetResponse>(
                "arm/reset",
                srf::msgs::ArmResetRequest{params["target"].as_string("all")});
            srf::Json result = srf::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("buzzer",
          [&context](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
            srf::msgs::BuzzerRequest request;
            request.frequency = static_cast<std::int32_t>(params["frequency"].as_int(2000));
            request.duration = static_cast<std::int32_t>(params["duration"].as_int(150));
            const auto response = context.services().call<srf::msgs::BuzzerRequest,
                                                          srf::msgs::BuzzerResponse>(
                "buzzer", request);
            srf::Json result = srf::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });
}

// 분리수거 탭: mission_manager 노드 (engine/nodes/mission/mission_manager.hpp).
//   recycle/start {text} | {skill, …}  명령 문장 또는 스킬 → action recycle 에 goal (진행·결과는 recycle/status · skills/status 토픽)
//   recycle/stop          하던 미션 (스킬 전부) 중지 · skills/stop {skill} 그 스킬만
using RecycleClient = srf::ActionClient<srf::msgs::String, srf::msgs::String, srf::msgs::String>;

void register_recycle_rpc(srf::viz_web::WebRpc& rpc, srf::Context& context) {
  srf_recycling_ws::register_recycle_action_codec();
  auto client = std::make_shared<RecycleClient>(context, "recycle");
  rpc.add("recycle/start", [client](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
    srf::Json result = srf::Json::object();
    try {
      const auto handle = client->send_goal(srf::msgs::String{params["skill"].is_string() ? params.dump() : params["text"].as_string()});
      result["accepted"] = handle->status() != srf::GoalStatus::Rejected;
      result["goal_id"] = handle->goal_id();
      if (!result["accepted"].as_bool()) result["error"] = "거부 — 같은 자원을 다른 스킬이 쓰는 중 (skills/status 의 rejected)";
    } catch (const std::exception& error) {
      result["accepted"] = false;
      result["error"] = std::string("mission 없음: ") + error.what();
    }
    return result;
  });
  // 셀 이동 (nav_cell_planner): {x, y, yaw?} → {ok, cells, gates, waypoints, accepted?} · 미션 정책 목록 (recycle/policies)
  for (const char* service : {"nav_cell/plan", "nav_cell/goto", "nav_cell/preview", "nav_cell/cancel", "recycle/policies", "skills/stop", "object_detector/model", "vla_pilot/model"}) {
    rpc.add(service, [&context, service](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
      try {
        const auto response = context.services().call<srf::msgs::String, srf::msgs::String>(service, srf::msgs::String{params.dump()});
        return srf::Json::parse(response.data).value_or(srf::Json(response.data));
      } catch (const std::exception& error) {
        srf::Json result = srf::Json::object();
        result["ok"] = false;
        result["error"] = std::string(service) + " 없음: " + error.what();
        return result;
      }
    });
  }
  // 바닥 노이즈 필터 (바닥 평면 맞춤) 켜기/끄기 {on: true|false} — RealSense 패널 → depth_processor (사용자 2026-12-14)
  rpc.add("depth_processor/set_floor_fit", [&context](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
    srf::Json result = srf::Json::object();
    try {
      const auto response = context.services().call<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>(
          "depth_processor/set_floor_fit", srf::msgs::SetBoolRequest{params["on"].as_bool()});
      result["success"] = response.success;
      result["message"] = response.message;
    } catch (const std::exception& error) {
      result["success"] = false;
      result["message"] = error.what();
    }
    return result;
  });
  for (const char* service : {"recycle/stop", "object_detector/watch"}) {  // watch: 검출 보기 켜기/끄기 (object_detector)
  rpc.add(service, [&context, service](const srf::Json&, const srf::viz_web::WebRpc::Notify&) {
    srf::Json result = srf::Json::object();
    try {
      const auto response = context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
          service, srf::msgs::TriggerRequest{});
      result["success"] = response.success;
      result["message"] = response.message;
    } catch (const std::exception& error) {
      result["success"] = false;
      result["message"] = error.what();
    }
    return result;
  });
  }
}

}  // namespace

int main(int argc, char** argv) {
  srf::viz_web::VizWebOptions options;
  options.overlay_root = SRF_RECYCLING_WS_VIZ_WEB_ROOT;

  bool help = false;
  std::string error;
  if (!srf::viz_web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) {
    return 0;
  }

  // 코어 플러그인 + srf_recycling_ws 프로젝트 플러그인.
  srf::viz_web::VizWebPluginRegistry registry;
  srf::viz_web::register_core_web_plugins(registry,
                                            {"slam", "navigation", "teleop", "diagnostics", "markers", "scheduler", "resources", "mapeditor"});
  registry.add("opencr", "OpenCR", "/plugins/opencr.js");
  registry.add("moveit", "MoveIt", "/plugins/moveit.js");
  registry.add("manipulator", "Manipulator", "/plugins/manipulator.js");
  registry.add("camera", "Camera", "/plugins/camera.js");
  registry.add("realsense", "RealSense", "/plugins/realsense.js");
  registry.add("recycle", "분리수거", "/plugins/recycle.js");
  registry.add("mission", "미션", "/plugins/mission.js");
  registry.add("object_detector", "Object Detector", "/plugins/object_detector.js");
  registry.add("vla", "VLA", "/plugins/vla.js");

  // 프로젝트 플러그인이 쓰는 토픽. 코어 웹 게이트웨이는 기본 토픽만 안다.
  options.forward_topics = {
      {"arm_status", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"map_name", srf::net::Kind::String, srf::QOS_LATCHED},
      {"moveit_status", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"moveit_state", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"moveit_target_pose", srf::net::Kind::Pose, srf::QOS_DEFAULT},
      {"moveit_arm", srf::net::Kind::Path, srf::QOS_DEFAULT},
      {"moveit_path", srf::net::Kind::Path, srf::QOS_DEFAULT},
      {"recycle/status", srf::net::Kind::String, srf::QOS_LATCHED},  // mission: 상태
      {"object_detector/seen", srf::net::Kind::String, srf::QOS_DEFAULT},     // 영상마다 검출 상자 · 기울기 · 3D · lock on (카메라)
      {"object_detector/status", srf::net::Kind::String, srf::QOS_LATCHED},  // 검출 보기 켜짐 · 검출기 오류 · 서버 /health · 요청 통계
      {"vla_pilot/status", srf::net::Kind::String, srf::QOS_LATCHED},        // VLA 집는 중 · 마지막 결과 · 서버 /health · 요청 통계
      {"recycling/truth", srf::net::Kind::String, srf::QOS_DEFAULT},  // 시뮬레이터 진실 판정
      {"camera/color/image_raw", srf::net::Kind::Image, srf::QOS_SENSOR_DATA},
      {"camera/depth/image_rect_raw", srf::net::Kind::Image, srf::QOS_SENSOR_DATA},
      {"camera/depth/image_rect_raw/process", srf::net::Kind::Image, srf::QOS_SENSOR_DATA},  // 가공 깊이 (depth_processor — 컬러에 정렬 · 거름 · 바닥 맞춤)
      {"camera/depth/image_rect_raw/process/pose", srf::net::Kind::String, srf::QOS_DEFAULT},  // 그 장의 고친 카메라 자세 · 바닥 맞춤 결과  // 원본 424x240 30 Hz (사용자 2026-12-09) — 선 위에서는 zlib
  };

  srf::net::PeerNetworkOptions network;
  network.name = "srf_recycling_ws_viz_web";
  if (!options.robot_host.empty()) {
    network.add_server(options.robot_host, options.robot_port);
  }
  network.token = options.token;
  srf::App app(nullptr, network);
  srf::viz_web::VizWeb web(std::move(options), std::move(registry), app.context());
  register_move_rpc(web.rpc(), app.context());
  register_arm_rpc(web.rpc(), app.context());
  register_recycle_rpc(web.rpc(), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
