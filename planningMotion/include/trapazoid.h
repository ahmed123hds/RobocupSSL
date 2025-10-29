#pragma once

#include "config.h"
#include "purePursuit.h"
#include "SplineGenerator.h"

class Trapazoid {
 private:
  Config& config;
  PurePursuit* p;
  SplineGenerator splineGen;
  bool pathGenerated = false;

 public:
  Trapazoid();
  ~Trapazoid() { delete p; }
  int currentWayPoint = 0;
  double dt = 0.016;
  std::vector<Eigen::Vector3d> splinedPath;
  void trapazoidProfile(std::vector<Eigen::Vector3d>& wayPoints,
                        int robotIndex, bool use_external_physics = false);
};