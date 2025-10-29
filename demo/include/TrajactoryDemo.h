#pragma once

#include <QTimer>
#include <memory>

#include "trapazoid.h"
#include "Waypoints.h"
#include "graphics.h"
#include "GrSimBridge.h"
#include "kinematics.h"

class TrajectoryDemo : public Graphics {
  Q_OBJECT;

 public:
  TrajectoryDemo(QWidget* event = nullptr);
  ~TrajectoryDemo() { }

 private:
  std::vector<Eigen::Vector3d> wayPoints = Waypoints::wayPoints;
  QTimer* timer = nullptr;
  Trapazoid trap;
  std::unique_ptr<GrSimBridge> grsim_bridge_;
  Kinematics kinematics_;
  bool use_grsim_;
  void updateTrajectory();
};