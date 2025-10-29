#pragma once
#include <Eigen/Dense>
#include <vector>

class PurePursuit {
 public:
  PurePursuit();
  Eigen::Vector2d findLookAheadPoint(
      const Eigen::Vector2d& robPos,
      const std::vector<Eigen::Vector3d>& wayPoints);
  double pathRemainingLength(Eigen::Vector2d& pos,
                             const std::vector<Eigen::Vector3d>& wayPoints);
  double lookAheadDistance = 0.05;

 private:
  struct pursuiteNode {
    int segmentIndex = 0;
    Eigen::Vector2d projVector = {0.0, 0.0};
    pursuiteNode() = default;
    pursuiteNode(int segmentIndex, const Eigen::Vector2d& projVector)
        : segmentIndex(segmentIndex), projVector(projVector) {}
  };
  pursuiteNode findNearestSegment(
      const Eigen::Vector2d& RobPos,
      const std::vector<Eigen::Vector3d>& wayPoints);
};