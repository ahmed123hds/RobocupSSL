#include "trapazoid.h"

#include <iostream>

Trapazoid::Trapazoid() : config(Config::getInstance()) {}

void Trapazoid::trapazoidProfile(std::vector<Eigen::Vector3d>& wayPoints,
                                 int robotIndex, bool use_external_physics) {
  double maxAcc = config.maxAcc;
  double maxVel = config.robMaxVel;
  std::vector<Eigen::Vector3d> robPos = config.getRobotPos();
  std::vector<Eigen::Vector3d> robVel = config.getRobotVel();

  if (robotIndex >= (int)robPos.size() || robotIndex >= (int)robVel.size()) {
    std::cerr << "[Trapazoid] Error: robotIndex " << robotIndex
              << " out of bounds" << std::endl;
    return;
  }

  Eigen::Vector3d pos = robPos[robotIndex];
  Eigen::Vector3d vel = robVel[robotIndex];

  Eigen::Vector2d robPosXY = pos.head<2>();
  Eigen::Vector2d goalPos = wayPoints.back().head<2>();
  Eigen::Vector2d direction = (goalPos - robPosXY).normalized();
  double distToGoal = (goalPos - robPosXY).norm();
  double currentSpeed = vel.head<2>().norm();

  // Calculate braking distance: d = v^2 / (2*a)
  double brakingDistance = (currentSpeed * currentSpeed) / (2.0 * maxAcc);

  // Reached goal
  if (distToGoal < 0.02) {
    vel.setZero();
    robVel[robotIndex] = vel;
    config.setRobotVel(robVel);
    return;
  }

  // Active braking phase - apply reverse velocity when close to goal
  if (use_external_physics && distToGoal < 0.08 && currentSpeed > 0.05) {
    // Apply reverse velocity to simulate motor braking (like real SSL robots)
    vel.head<2>() = -0.8 * vel.head<2>();
    robVel[robotIndex] = vel;
    config.setRobotVel(robVel);
    std::cout << "[Trap] ACTIVE BRAKING! Dist: " << distToGoal
              << " Speed: " << currentSpeed << std::endl;
    return;
  }

  double targetSpeed = 0.0;

  // Trapezoidal profile: accelerate, cruise, or decelerate
  if (distToGoal > brakingDistance + 0.3) {
    // Acceleration phase
    targetSpeed = std::min(currentSpeed + maxAcc * dt, maxVel);
  } else {
    // Deceleration phase
    targetSpeed = std::max(currentSpeed - maxAcc * dt, 0.0);
  }

  vel.head<2>() = targetSpeed * direction;

  // Only update position if NOT using external physics
  if (!use_external_physics) {
    pos += vel * dt;
    robPos[robotIndex] = pos;
    config.setRobotPos(robPos);
  }

  robVel[robotIndex] = vel;
  config.setRobotVel(robVel);

  // Debug output
  std::cout << "[Trap] Pos: (" << pos.x() << ", " << pos.y()
            << ") Vel: (" << vel.x() << ", " << vel.y()
            << ") Speed: " << currentSpeed
            << " Dist: " << distToGoal << std::endl;
}