#include "Waypoints.h"

// Simple straight line test trajectory
const std::vector<Eigen::Vector3d> Waypoints::wayPoints = {
    {0.0, 0.0, 0.0},  // Start at center
    {0.0, 1.0, 0.0},  // Move 3 meters in +X direction (straight line)
};

// Original trapezoid trajectory (commented for testing)
// const std::vector<Eigen::Vector3d> Waypoints::wayPoints = {
//     {-1.5, 1.0, 0.0},   // Start near robot's position
//     {-1.0, 1.0, 0.0},
//     {0.0, 1.0, 0.0},
//     {1.0, 1.0, 0.0},
//     {2.0, 1.0, 0.0},
//     {2.0, 0.0, 0.0},
//     {0.0, 0.0, 0.0},
// };

// Circle trajectory - sample points around a circle
const std::vector<Eigen::Vector3d> Waypoints::wayPoints1 = []() {
  std::vector<Eigen::Vector3d> circle;
  double centerX = 1.0;
  double centerY = 1.0;
  double radius = 2.0;
  int numPoints = 20;  // 16 points around circle
  circle.push_back({0.0, 0.0, 0.0});
  for (int i = 0; i < numPoints; ++i) {
    double angle = 2.0 * M_PI * i / numPoints;
    double x = centerX + radius * cos(angle);
    double y = centerY + radius * sin(angle);
    circle.push_back({x, y, 0.0});
  }

  return circle;
}();
