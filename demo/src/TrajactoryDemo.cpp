#include "TrajactoryDemo.h"

#include <iostream>
using namespace std;

TrajectoryDemo::TrajectoryDemo(QWidget* event) : Graphics(event) {
  // Set trajectory path for visualization
  trajectoryPath = trap.splinedPath;

  // Initialize grSim bridge
  grsim_bridge_ = std::make_unique<GrSimBridge>();
  use_grsim_ = grsim_bridge_->init();

  if (use_grsim_) {
    std::cout << "Successfully connected to grSim simulator" << std::endl;

    // Turn off all other robots using turnon=false
    for (int i = 1; i < 12; i++) {
      // grsim_bridge_->setRobotPose()
      //  Turn off blue robot i
      grsim_bridge_->setRobotPose(i, false, 0, 0, 0, false);
    }
    for (int i = 0; i < 12; i++) {
      // Turn off all yellow robots
      grsim_bridge_->setRobotPose(i, true, 10, 10, 0, false);
    }

    // Place robot 0 at start of trajectory
    double start_x = wayPoints[0].x();
    double start_y = wayPoints[0].y();
    double start_theta = 0.0;
    grsim_bridge_->setRobotPose(0, false, start_x, start_y, start_theta);
    std::cout << "[Setup] Placed robot 0 at start position: (" << start_x
              << ", " << start_y << ")" << std::endl;
  } else {
    std::cout
        << "Failed to connect to grSim - running in visualization-only mode"
        << std::endl;
  }

  timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &TrajectoryDemo::updateTrajectory);
  timer->start(16);
}

void TrajectoryDemo::updateTrajectory() {
  int robotIndex = 0;
  int robot_id = 0;  // Blue robot #0
  bool is_yellow = false;

  // If using grSim, receive vision data and update robot position
  if (use_grsim_) {
    if (grsim_bridge_->receiveVision()) {
      Eigen::Vector3d grsim_pose;
      if (grsim_bridge_->getRobotPose(robot_id, is_yellow, grsim_pose)) {
        std::vector<Eigen::Vector3d> robPos = config_.getRobotPos();
        robPos[robotIndex] = grsim_pose;
        config_.setRobotPos(robPos);

        // Debug: Print vision vs goal
        static int print_counter = 0;
        if (print_counter++ % 60 == 0) {
          std::cout << "\n=== VISION DEBUG ===" << std::endl;
          std::cout << "Vision Position: x=" << grsim_pose.x()
                    << " y=" << grsim_pose.y()
                    << " theta=" << grsim_pose.z() << std::endl;
          std::cout << "Goal Position: x=" << wayPoints.back().x()
                    << " y=" << wayPoints.back().y() << std::endl;
          std::cout << "Distance to goal: "
                    << (wayPoints.back().head<2>() - grsim_pose.head<2>()).norm()
                    << " meters" << std::endl;
          std::cout << "==================\n" << std::endl;
        }
      }
    }
  }

  // Run trajectory planner only if we have valid robot position
  std::vector<Eigen::Vector3d> check_pos = config_.getRobotPos();
  if (!check_pos.empty() && robotIndex < check_pos.size()) {
    trap.trapazoidProfile(wayPoints, robotIndex, use_grsim_);
  }

  // If using grSim, send velocity commands
  if (use_grsim_) {
    std::vector<Eigen::Vector3d> robPos = config_.getRobotPos();
    std::vector<Eigen::Vector3d> robVel = config_.getRobotVel();
    if (robotIndex < robVel.size() && robotIndex < robPos.size()) {
      Eigen::Vector3d worldVel = robVel[robotIndex];
      double robot_yaw = robPos[robotIndex].z();

      // Convert world frame velocity to body frame
      Eigen::Vector3d bodyVel = kinematics_.worldToBody(worldVel, robot_yaw);

      grsim_bridge_->sendCommand(robot_id, is_yellow, bodyVel.x(), bodyVel.y(),
                                 bodyVel.z());
    }
  }

  update();
}