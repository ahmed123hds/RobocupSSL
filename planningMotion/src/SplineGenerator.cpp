#include "SplineGenerator.h"

#include <cmath>
#include <iostream>

#include "PathRefiner.h"
#include "tinysplinecxx.h"

SplineGenerator::SplineGenerator() : spline(nullptr), splineGenerated(false) {}

SplineGenerator::~SplineGenerator() {
  if (spline) {
    delete spline;
  }
}

std::vector<Eigen::Vector3d> SplineGenerator::generateSpline(
    const std::vector<Eigen::Vector3d>& waypoints, double sampleDistance) {
  if (waypoints.size() < 2) {
    return waypoints;
  }

  // ADAPTIVE REFINEMENT: Add more waypoints near corners using dot product
  std::vector<Eigen::Vector3d> refinedWaypoints = PathRefiner::refineWaypoints(
      waypoints,
      0.7,   // Detect corners sharper than 45° (cos(45°) ≈ 0.7)
      0.05,  // 5cm spacing near corners
      0.3    // 30cm spacing on straights
  );

  // Extract 2D points from refined waypoints for interpolation
  std::vector<tinyspline::real> points;
  for (const auto& wp : refinedWaypoints) {
    points.push_back(wp.x());
    points.push_back(wp.y());
  }

  // Use B-spline for smoother curves
  if (spline) {
    delete spline;
  }
  size_t degree = std::min((size_t)3, refinedWaypoints.size() - 1);
  spline = new tinyspline::BSpline(refinedWaypoints.size(), 2, degree);
  spline->setControlPoints(points);
  splineGenerated = true;

  // Calculate total path length (approximate)
  double totalLength = 0;
  for (size_t i = 0; i < waypoints.size() - 1; ++i) {
    totalLength += (waypoints[i + 1].head<2>() - waypoints[i].head<2>()).norm();
  }

  // Number of samples
  int numSamples = std::max(10, (int)(totalLength / sampleDistance));

  std::cout << "[Spline] Number of Samples: " << numSamples << std::endl;

  // Sample the B-spline
  std::vector<Eigen::Vector3d> splinePath;
  for (int i = 0; i <= numSamples; ++i) {
    tinyspline::real u =
        (tinyspline::real)i / numSamples;  // Parameter from 0 to 1
    std::vector<tinyspline::real> result = spline->eval(u).result();
    splinePath.push_back({result[0], result[1], 0.0});
  }

  std::cout << "[Spline] Generated " << splinePath.size() << " points from "
            << waypoints.size()
            << " waypoints (Cubic Natural Spline Interpolation)" << std::endl;

  return splinePath;
}

double SplineGenerator::calculateCurvatureAt(double u) {
  if (!splineGenerated || !spline) {
    return 0.0;
  }

  // Get first derivative (velocity/tangent)
  tinyspline::BSpline derivative1 = spline->derive();
  std::vector<tinyspline::real> vel = derivative1.eval(u).result();

  // Get second derivative (acceleration)
  tinyspline::BSpline derivative2 = derivative1.derive();
  std::vector<tinyspline::real> acc = derivative2.eval(u).result();

  // Curvature formula: κ = |v × a| / |v|³
  // For 2D: cross product = vx*ay - vy*ax
  double vx = vel[0];
  double vy = vel[1];
  double ax = acc[0];
  double ay = acc[1];

  double cross = vx * ay - vy * ax;
  double v_mag = std::sqrt(vx * vx + vy * vy);

  if (v_mag < 1e-6) {
    return 0.0;
  }

  double curvature = std::abs(cross) / (v_mag * v_mag * v_mag);
  return curvature;
}

double SplineGenerator::findClosestU(const Eigen::Vector2d& pos, int samples) {
  if (!splineGenerated || !spline) {
    return 0.0;
  }

  double minDist = std::numeric_limits<double>::max();
  double closestU = 0.0;

  for (int i = 0; i <= samples; ++i) {
    double u = (double)i / samples;
    std::vector<tinyspline::real> point = spline->eval(u).result();

    double dx = point[0] - pos.x();
    double dy = point[1] - pos.y();
    double dist = std::sqrt(dx * dx + dy * dy);

    if (dist < minDist) {
      minDist = dist;
      closestU = u;
    }
  }

  return closestU;
}

double SplineGenerator::getVelocityLimit(double curvature,
                                         double lateralAccelMax) {
  if (curvature < 1e-6) {
    // Straight line: no velocity limit
    return 2.5;  // Very large number
  }

  // v_max = sqrt(a_lateral_max / κ)
  double v_limit = std::sqrt(lateralAccelMax / curvature);
  return v_limit;
}
