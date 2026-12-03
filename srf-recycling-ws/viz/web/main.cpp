#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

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

// AI 패널: prompt_input 서비스 → coordinator.
//   prompt/submit  문장 → 작업 접수 (진행은 prompt/status 토픽, task·step 은 coordinator/job 토픽)
//   prompt/preview 문장 → 실행 없이 계획 (LLM 이라 수 초~수십 초: 바로 {"pending":true} 로 답하고
//                  결과는 이벤트 "prompt/preview" 로. RPC 는 워커 하나라 기다리면 비상 정지까지 밀린다)
//   prompt/cancel  하던 작업 전부 취소 · prompt/cancel_goal 그 goal_id 의 작업 하나만 취소 (병렬로 도는 다른 작업은 계속)
//   prompt/stop 비상 정지 (작업 취소 + 바퀴·팔·VLA·Nav 정지)
void register_prompt_rpc(srf::viz_web::WebRpc& rpc, srf::Context& context) {
  const auto text_call = [&context](const std::string& service, const std::string& text) {
    srf::Json result = srf::Json::object();
    try {
      const auto response = context.services().call<srf::msgs::String, srf::msgs::String>(service, srf::msgs::String{text});
      result["raw"] = response.data;
    } catch (const std::exception& error) {
      result["ok"] = false;
      result["accepted"] = false;
      result["error"] = error.what();
    }
    return result;
  };
  rpc.add("prompt/submit", [text_call](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
    return text_call("prompt/submit", params["text"].as_string());
  });
  rpc.add("prompt/preview", [text_call](const srf::Json& params, const srf::viz_web::WebRpc::Notify& notify) {
    const std::string text = params["text"].as_string();
    // ponytail: 요청마다 분리 스레드. 미리 보기를 연달아 수십 번 누르면 스레드도 그만큼 — 그럴 일이 생기면 큐로.
    std::thread([text_call, notify, text] {
      srf::Json event = text_call("prompt/preview", text);
      event["text"] = text;
      notify("prompt/preview", event);
    }).detach();
    srf::Json result = srf::Json::object();
    result["pending"] = true;
    return result;
  });
  rpc.add("prompt/cancel_goal", [text_call](const srf::Json& params, const srf::viz_web::WebRpc::Notify&) {
    return text_call("prompt/cancel_goal", params["goal_id"].as_string());
  });
  for (const char* service : {"prompt/cancel", "prompt/stop"}) {
    rpc.add(service, [&context, name = std::string(service)](const srf::Json&, const srf::viz_web::WebRpc::Notify&) {
      srf::Json result = srf::Json::object();
      try {
        const auto response = context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
            name, srf::msgs::TriggerRequest{});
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

// LLM/VLM/VLA/Detect 모델 목록·선택은 각 노드의 */models, */model 서비스가 처리한다 (노드는 서버에 그대로 전한다).
void register_ai_model_rpc(srf::viz_web::WebRpc& rpc, srf::Context& context) {
  for (const char* service : {"llm/models", "vlm/models", "vla/models", "detect/models"}) {
    rpc.add(service, [&context, name = std::string(service)](const srf::Json&,
                                                             const srf::viz_web::WebRpc::Notify&) -> srf::Json {
      try {
        const auto response = context.services().call<srf::msgs::String, srf::msgs::String>(
            name, srf::msgs::String{"{}"});
        return srf::Json::parse(response.data).value_or(srf::Json(response.data));
      } catch (const std::exception& error) {
        srf::Json result = srf::Json::object();
        result["ok"] = false;
        result["error"] = error.what();
        return result;
      }
    });
  }
  for (const char* service : {"llm/model", "vlm/model", "vla/model", "detect/model"}) {
    rpc.add(service, [&context, name = std::string(service)](const srf::Json& params,
                                                             const srf::viz_web::WebRpc::Notify&) -> srf::Json {
      try {
        const auto response = context.services().call<srf::msgs::String, srf::msgs::String>(
            name, srf::msgs::String{params.dump()});
        return srf::Json::parse(response.data).value_or(srf::Json(response.data));
      } catch (const std::exception& error) {
        srf::Json result = srf::Json::object();
        result["ok"] = false;
        result["error"] = error.what();
        return result;
      }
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
  registry.add("rl_nav", "RL Nav", "/plugins/rl_nav.js");
  registry.add("manipulator", "Manipulator", "/plugins/manipulator.js");
  registry.add("camera", "Camera", "/plugins/camera.js");
  registry.add("ai", "AI", "/plugins/ai.js");

  // 프로젝트 플러그인이 쓰는 토픽. 코어 웹 게이트웨이는 기본 토픽만 안다.
  options.forward_topics = {
      {"arm_status", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"map_name", srf::net::Kind::String, srf::QOS_LATCHED},
      {"moveit_status", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"moveit_state", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"moveit_target_pose", srf::net::Kind::Pose, srf::QOS_DEFAULT},
      {"moveit_arm", srf::net::Kind::Path, srf::QOS_DEFAULT},
      {"moveit_path", srf::net::Kind::Path, srf::QOS_DEFAULT},
      {"rl_nav_status", srf::net::Kind::String, srf::QOS_LATCHED},
      {"rl_nav_model_list", srf::net::Kind::String, srf::QOS_LATCHED},
      {"prompt/status", srf::net::Kind::String, srf::QOS_DEFAULT},  // prompt_input: coordinator 진행·결과
      {"prompt/jobs", srf::net::Kind::String, srf::QOS_LATCHED},     // prompt_input: 작업 목록 (대기·진행·끝)
      {"coordinator/job", srf::net::Kind::String, srf::QOS_LATCHED},     // 지금 job: task · step 기록과 상태
      {"coordinator/status", srf::net::Kind::String, srf::QOS_DEFAULT},  // 진행·결과 (사람·스케줄 누가 맡겼든)
      {"coordinator/vocabulary", srf::net::Kind::String, srf::QOS_LATCHED},  // task · step 어휘
      {"recycling/truth", srf::net::Kind::String, srf::QOS_DEFAULT},  // 시뮬레이터 진실 판정
      {"vlm/status", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"vla/status", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"pick/status", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"nav/status", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"sim_graspable", srf::net::Kind::Path, srf::QOS_DEFAULT},
      {"grasp_info", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"ai_info", srf::net::Kind::String, srf::QOS_LATCHED},
      {"robot_context", srf::net::Kind::String, srf::QOS_DEFAULT},
      {"camera/color/image_raw", srf::net::Kind::Image, srf::QOS_SENSOR_DATA},
      {"camera/depth/image_rect_raw", srf::net::Kind::Image, srf::QOS_SENSOR_DATA},
      {"pi_camera/image_raw", srf::net::Kind::Image, srf::QOS_SENSOR_DATA},
  };

  srf::net::PeerNetworkOptions network;
  network.name = "srf_recycling_ws_viz_web";
  if (!options.robot_host.empty()) {
    network.add_server(options.robot_host, options.robot_port);
  }
  network.token = options.token;
  network.rpc_timeout_sec = 60.0;  // prompt/preview 는 LLM 을 기다린다 (원격 서비스 기본 5초, llm 노드 시간 제한과 같게)
  srf::App app(nullptr, network);
  srf::viz_web::VizWeb web(std::move(options), std::move(registry), app.context());
  register_move_rpc(web.rpc(), app.context());
  register_arm_rpc(web.rpc(), app.context());
  register_prompt_rpc(web.rpc(), app.context());
  register_ai_model_rpc(web.rpc(), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
