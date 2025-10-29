#pragma once

#include <Eigen/Dense>
#include <vector>

class PathRefiner {
 public:
  // Adaptively add waypoints based on corner sharpness
  static std::vector<Eigen::Vector3d> refineWaypoints(
      const std::vector<Eigen::Vector3d>& waypoints,
      double cornerThreshold = 0.7,  // cos(45°) ≈ 0.7, detects corners > 45°
      double cornerDensity = 0.05,   // 5cm spacing near corners
      double straightDensity = 0.3   // 30cm spacing on straights
  );

 private:
  // Calculate angle between three points using dot product
  static double calculateCornerSharpness(
      const Eigen::Vector3d& p0,
      const Eigen::Vector3d& p1,
      const Eigen::Vector3d& p2
  );

  // Add intermediate points between two waypoints
  static void addIntermediatePoints(
      std::vector<Eigen::Vector3d>& result,
      const Eigen::Vector3d& start,
      const Eigen::Vector3d& end,
      double spacing
  );
};
