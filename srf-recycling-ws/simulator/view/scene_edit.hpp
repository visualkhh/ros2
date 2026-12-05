#pragma once

#include <QMouseEvent>

#include "view/scene_pick.hpp"
#include "view/shared_scene.hpp"

namespace srf_recycling_ws::sim {

// Ctrl + 마우스로 장면을 고친다 (두 화면, GPU·CPU, 이 같은 상태를 쓰도록 여기에 둔다). 이벤트를 먹었으면 true (그러면 카메라는 안 돈다).
//   Ctrl+왼쪽 끌기          물체를 바닥 위에서 옮긴다 (빈 바닥 클릭이면 물품을 새로 놓는다: 캔·페트·종이 순)
//   Ctrl+Shift+왼쪽 끌기    물품을 위아래로 든다 (놓으면 떨어진다)
//   Ctrl+Alt+왼쪽 끌기      물체를 돌린다 (물품은 끈 방향, 장애물 상자는 가로·세로)
//   Ctrl+Alt+Shift+끌기     물품을 눕히고 세운다 (위로 끌면 세우고 아래로 끌면 눕힌다)
//   Ctrl+오른쪽 클릭        물체를 치운다
// macOS: Qt 는 ⌘ 를 Ctrl, Control 키를 Meta 로 준다. 그리고 Control+클릭은 macOS 가 오른쪽 클릭으로 바꿔 보낸다.
//   그래서 Control·⌘ 둘 다 Ctrl 로 받고, "Meta(=Control)+오른쪽" 은 Control+왼쪽 클릭으로 본다.
//   맥에서 치우기는 ⌘+오른쪽 클릭 (두 손가락 클릭) 이다.
class SceneEditor {
 public:
  bool press(SharedScene& scene, const QMouseEvent* event, const render::Camera& camera) {
    const auto mods = event->modifiers();
#ifdef Q_OS_MACOS
    const bool control_click = event->button() == Qt::RightButton && (mods & Qt::MetaModifier);  // macOS 가 바꾼 Control+왼쪽
    const bool ctrl = (mods & Qt::ControlModifier) || (mods & Qt::MetaModifier);
#else
    const bool control_click = false;
    const bool ctrl = mods & Qt::ControlModifier;
#endif
    const bool left = event->button() == Qt::LeftButton || control_click;
    const bool right = event->button() == Qt::RightButton && !control_click;
    if (!ctrl || !(left || right) || !scene.edit) return false;
    const QPointF at = event->position();
    std::vector<render::Instance> instances;
    {
      std::lock_guard<std::mutex> lock(scene.mutex);
      instances = scene.instances;
    }
    const auto hit = pick_object(instances, camera, at.x(), at.y());
    if (right) {  // 치우기
      if (hit) scene.edit(edit_json("remove", *hit));
      return true;
    }
    const bool shift = event->modifiers() & Qt::ShiftModifier, alt = event->modifiers() & Qt::AltModifier;
    if (hit) {
      mode_ = shift && alt ? Mode::Tip : shift ? Mode::Lift : alt ? Mode::Rotate : Mode::Move;
      if ((mode_ == Mode::Lift || mode_ == Mode::Tip) && hit->obstacle) return true;  // 상자는 바닥에 서 있다
      tipped_ = 0;
      dragging_ = true;
      hit_ = *hit;
      start_y_ = at.y();
      pixels_per_meter_ = pixels_per_meter_up(camera, hit->x, hit->y, hit->z);
      return true;
    }
    if (!shift && !alt) {  // 빈 바닥: 물품을 놓는다
      if (const auto g = ground_point(camera, at.x(), at.y())) {
        static const char* const kinds[] = {"can", "pet", "paper"};
        scene.edit(std::string("{\"action\":\"add\",\"kind\":\"item\",\"category\":\"") + kinds[next_++ % 3] + "\"" +
                   field("x", g->first) + field("y", g->second) + "}");
      }
    }
    return true;
  }

  bool move(SharedScene& scene, const QMouseEvent* event, const render::Camera& camera) {
    if (!dragging_ || !scene.edit) return false;
    const QPointF at = event->position();
    switch (mode_) {
      case Mode::Move:
        if (const auto g = ground_point(camera, at.x(), at.y())) scene.edit(edit_json("move", hit_, field("x", g->first) + field("y", g->second)));
        break;
      case Mode::Lift: {  // 화면 위로 끈 만큼 올린다
        const double z = std::max(0.0, hit_.z + (start_y_ - at.y()) / pixels_per_meter_);
        scene.edit(edit_json("lift", hit_, field("z", z) + ",\"hold\":true"));
        lifted_ = true;
        break;
      }
      case Mode::Tip: {  // 화면 위로 25 화소 넘게 끌면 세우고, 아래로 넘게 끌면 눕힌다 (바뀔 때 한 번만 보낸다)
        const double dy = start_y_ - at.y();
        const int want = dy > 25.0 ? 1 : dy < -25.0 ? -1 : 0;
        if (want != 0 && want != tipped_) {
          scene.edit(edit_json("tip", hit_, std::string(",\"lying\":") + (want < 0 ? "true" : "false")));
          tipped_ = want;
        }
        break;
      }
      case Mode::Rotate:
        if (const auto g = ground_point(camera, at.x(), at.y())) {
          const double yaw = std::atan2(g->second - hit_.y, g->first - hit_.x);
          if (hit_.obstacle) scene.edit(edit_json("rotate", hit_, std::string(",\"along_x\":") + (std::abs(std::cos(yaw)) >= std::abs(std::sin(yaw)) ? "true" : "false")));
          else scene.edit(edit_json("rotate", hit_, field("yaw", yaw)));
        }
        break;
    }
    return true;
  }

  bool release(SharedScene& scene) {
    const bool was = dragging_;
    if (was && mode_ == Mode::Lift && lifted_ && scene.edit) scene.edit(edit_json("lift", hit_, field("z", hit_.z) + ",\"hold\":false"));  // 놓는다: 중력으로 떨어진다
    dragging_ = lifted_ = false;
    return was;
  }

 private:
  enum class Mode { Move, Lift, Rotate, Tip };
  int tipped_ = 0;  // 마지막으로 보낸 방향 (1 세움, -1 눕힘)
  bool dragging_ = false, lifted_ = false;
  Mode mode_ = Mode::Move;
  SceneHit hit_;
  double start_y_ = 0.0, pixels_per_meter_ = 300.0;
  int next_ = 0;
};

}  // namespace srf_recycling_ws::sim
