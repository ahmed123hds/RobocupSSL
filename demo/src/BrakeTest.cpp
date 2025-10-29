#include "BrakeTest.h"

#include <iostream>

BrakeTest::BrakeTest(QWidget* event) : Graphics(event) {
  grsim_bridge_ = std::make_unique<GrSimBridge>();
  use_grsim_ = grsim_bridge_->init();

  if (use_grsim_) {
    std::cout << "Successfully connected to grSim simulator" << std::endl;

    // Turn off all other robots
    for (int i = 1; i < 12; i++) {
      grsim_bridge_->setRobotPose(i, false, 0, 0, 0, false);
    }
    for (int i = 0; i < 12; i++) {
      grsim_bridge_->setRobotPose(i, true, 10, 10, 0, false);
    }

    // Place robot 0 at center facing +X
    grsim_bridge_->setRobotPose(0, false, 0, 0, 0);
    std::cout << "[BrakeTest] Robot placed at origin" << std::endl;
  }

  start_time_ = std::chrono::steady_clock::now();
  phase_ = ACCELERATE;

  timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &BrakeTest::testBraking);
  timer->start(16);  // ~60Hz
}

void BrakeTest::testBraking() {
  int robot_id = 0;
  bool is_yellow = false;

  // Get vision data
  if (use_grsim_ && grsim_bridge_->receiveVision()) {
    Eigen::Vector3d grsim_pose;
    if (grsim_bridge_->getRobotPose(robot_id, is_yellow, grsim_pose)) {
      robot_pos_ = grsim_pose;
    }
  }

  // Calculate elapsed time
  auto now = std::chrono::steady_clock::now();
  auto elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time_)
          .count();
  double elapsed_sec = elapsed / 1000.0;

  Eigen::Vector3d vel;
  vel.setZero();

  switch (phase_) {
    case ACCELERATE:
      // Push robot until it reaches 1 meter
      if (robot_pos_.x() < 0.5) {
        vel.x() = 2.5;  // 2.5 m/s
        vel.y() = 0;
        vel.z() = 0;
        std::cout << "[BrakeTest] PUSHING: pos=(" << robot_pos_.x() << ", "
                  << robot_pos_.y() << ") speed=2.5 m/s" << std::endl;
      } else {
        phase_ = BRAKE;
        brake_start_pos_ = robot_pos_;
        brake_start_time_ = now;
        std::cout
            << "\n[BrakeTest] ===== REACHED 1 METER, RELEASING (vel=0) ====="
            << std::endl;
        std::cout << "[BrakeTest] Position at release: ("
                  << brake_start_pos_.x() << ", " << brake_start_pos_.y() << ")"
                  << std::endl;
      }
      break;

    case BRAKE: {
      // Set velocity to ZERO and let robot coast from momentum
      vel.x() = 0.0;
      vel.y() = 0.0;
      vel.z() = 0.0;

      auto brake_elapsed =
          std::chrono::duration_cast<std::chrono::milliseconds>(
              now - brake_start_time_)
              .count();
      double brake_sec = brake_elapsed / 1000.0;

      double dist_coasted = robot_pos_.x() - brake_start_pos_.x();
      std::cout << "[BrakeTest] COASTING (vel=0): t=" << brake_sec << " pos=("
                << robot_pos_.x() << ", " << robot_pos_.y()
                << ") coasted=" << dist_coasted << "m" << std::endl;

      // Stop after 3 seconds to see final result
      if (brake_sec > 3.0) {
        phase_ = STOPPED;
        std::cout << "\n[BrakeTest] ===== FINAL RESULT =====" << std::endl;
        std::cout << "[BrakeTest] Released velocity at: x="
                  << brake_start_pos_.x() << "m" << std::endl;
        std::cout << "[BrakeTest] Final position: x=" << robot_pos_.x() << "m"
                  << std::endl;
        std::cout << "[BrakeTest] Total coasting distance: " << dist_coasted
                  << " meters" << std::endl;
        std::cout << "[BrakeTest] (Robot coasted "
                  << (dist_coasted / brake_start_pos_.x()) * 100
                  << "% of driven distance)" << std::endl;
      }
    } break;

    case STOPPED:
      vel.setZero();
      break;
  }

  // Send velocity command to grSim
  if (use_grsim_) {
    // Convert to body frame (robot facing +X at theta=0, so no conversion
    // needed)
    grsim_bridge_->sendCommand(robot_id, is_yellow, vel.x(), vel.y(), vel.z());
  }

  update();
}
