#pragma once

#include <QTimer>
#include <chrono>
#include <memory>

#include "GrSimBridge.h"
#include "graphics.h"

class BrakeTest : public Graphics {
  Q_OBJECT

 public:
  explicit BrakeTest(QWidget* event = nullptr);

 private slots:
  void testBraking();

 private:
  enum Phase { ACCELERATE, BRAKE, STOPPED };

  QTimer* timer;
  std::unique_ptr<GrSimBridge> grsim_bridge_;
  bool use_grsim_;

  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point brake_start_time_;
  Phase phase_;

  Eigen::Vector3d robot_pos_;
  Eigen::Vector3d brake_start_pos_;
};
