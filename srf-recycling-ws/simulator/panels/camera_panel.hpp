#pragma once

#include <QWidget>

#include <cstdint>

class QLabel;
class QTimer;

namespace srf_recycling_ws::sim {

class SimulatorRealSense;

// 시뮬레이터 Qt 창 오른쪽에 붙는 카메라 미리보기: 손목 D435 (color · depth).
// 시뮬레이션 스레드가 만든 최신 color/depth를 복사해서 그린다.
class CameraPanel final : public QWidget {
 public:
  explicit CameraPanel(SimulatorRealSense& camera, QWidget* parent = nullptr);

 private:
  void refresh();

  SimulatorRealSense& camera_;
  QLabel* color_ = nullptr;
  QLabel* depth_ = nullptr;
  QLabel* stats_ = nullptr;
  QTimer* timer_ = nullptr;
};

}  // namespace srf_recycling_ws::sim
