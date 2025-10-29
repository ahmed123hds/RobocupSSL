#pragma once

#include <Eigen/Dense>
#include <vector>

// Forward declaration
namespace tinyspline {
class BSpline;
}

class SplineGenerator {
 public:
  SplineGenerator();
  ~SplineGenerator();

  // Generate smooth B-spline path from waypoints using tinyspline
  std::vector<Eigen::Vector3d> generateSpline(
      const std::vector<Eigen::Vector3d>& waypoints,
      double sampleDistance = 0.05  // Sample every 10cm
  );

  // Calculate curvature at specific u parameter (0 to 1) using spline
  // derivatives
  double calculateCurvatureAt(double u);

  // Find closest u parameter for given position
  double findClosestU(const Eigen::Vector2d& pos, int samples = 50);

  // Get velocity limit based on curvature
  double getVelocityLimit(double curvature, double lateralAccelMax = 2.0);

 private:
  tinyspline::BSpline* spline;
  bool splineGenerated;
};
