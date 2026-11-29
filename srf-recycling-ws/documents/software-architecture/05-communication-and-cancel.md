# 05. Service·Action·Topic과 작업 취소

[아키텍처 목차](README.md)

## 언제 무엇을 쓰나

| 방식 | 의미 | 이 프로젝트의 예 |
|---|---|---|
| Service | 요청/응답이 짧고 단일 결과가 필요한 호출 | `prompt/submit`, `coordinator/stop`, `scheduler/add` |
| Action | 오래 걸리고 중간 진행·취소·최종 결과가 필요한 작업 | `coordinator/task`, `llm/parse`, `vla/execute`, Nav2 |
| Topic | 비동기 상태·센서·계획을 구독자에게 배포 | `coordinator/plan`, `coordinator/status`, `prompt/status`, `odom` |

## Service server 만들기와 호출하기

`prompt_input`에서 service를 등록하는 패턴:

```cpp
create_service<srf::msgs::String, srf::msgs::String>(
    "prompt/submit",
    [this](const srf::msgs::String& request) {
      return submit(request);
    });
```

Service client 호출 패턴:

```cpp
auto response = context().services().call<
    srf::msgs::TriggerRequest,
    srf::msgs::TriggerResponse>(
        "coordinator/stop", srf::msgs::TriggerRequest{});
```

Service 이름과 request/response 타입은 server와 client가 일치해야 합니다. 실제 코드에서 호출은 예외 처리로 감싸 상대 노드 부재를 처리합니다.

## Action server/client와 진행

Coordinator는 `coordinator/task` action server를 소유합니다. `execute(handle)`은 goal 문장을 읽고 일하는 동안 `report()`를 통해 feedback을 게시하고 마지막 JSON을 result로 반환합니다.

```cpp
server_ = std::make_unique<TaskServer>(
    context, "coordinator/task",
    [this](TaskHandle& handle) { return execute(handle); },
    [this](const srf::msgs::String&) {
      std::lock_guard<std::mutex> lock(task_mutex_);
      if (current_ != nullptr) current_->request_cancel();
      return true;
    });
```

Client는 `send_goal(goal, feedback_callback)`로 보내고, 반환한 handle에서 `goal_id()`, `result(timeout)` 및 `cancel(goal_id)`를 사용합니다. 예를 들어 PromptInput은 Coordinator goal ID를 UI가 식별할 수 있도록 반환합니다.

## 상태는 목적에 따라 두 군데

- `coordinator/plan`: 임무 intent, 입력 문장, 단계 배열과 상태. latched로 최신 계획을 late subscriber에게도 제공
- `coordinator/status`: 누가 작업을 요청했든 현재 진행 상태를 topic broadcast
- action feedback: 해당 goal을 보낸 client에게 직접 진행 알림
- `prompt/status`: PromptInput이 feedback JSON에 `goal_id`, `text`를 붙여 UI에 중계

단계 상태 예시는 `pending → running → done`, 또는 `failed/skipped/cancelled`입니다.

## 취소, 선점, 비상 정지

- **사용자 취소**: PromptInput은 `coordinator/plan`을 구독해 running `goal_id`를 기억하고 `task_->cancel(goal)`을 호출합니다.
- **새 명령 선점**: Coordinator action server의 cancel callback이 현재 goal에 취소를 요청합니다. 현재 동작을 끝내는 동안 watcher가 취소를 감지해 정지를 전파합니다.
- **비상 정지**: `prompt/stop` → `coordinator/stop` service. Coordinator가 현재 task 취소를 요청하고 `emergency_stop()`에서 wheel output, VLA/pick/nav stop service 및 저장된 하위 action goal을 취소합니다.

취소는 goal 생명주기이고 stop은 물리 동작을 즉시 멈추려는 경로입니다. 두 기능은 사용자 목적이 다르므로 구분되어 있습니다.

## 코드로 확인

- [PromptInput services, goal client, plan subscription](../../engine/nodes/prompt_input/prompt_input.cpp)
- [Coordinator action server, stop service, feedback](../../engine/nodes/coordinator/coordinator.cpp)
- [Nav behavior action servers와 stop](../../engine/nodes/nav_behavior/nav_behavior_node.cpp)

[이전: 분리수거 미션](04-sorting-mission.md) · [다음: 안전·테스트](06-safety-and-testing.md)
