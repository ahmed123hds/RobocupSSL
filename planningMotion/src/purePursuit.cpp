#include <limits>
#include "purePursuit.h"
#include<iostream>
PurePursuit::PurePursuit(){}


PurePursuit::pursuiteNode PurePursuit::findNearestSegment(const Eigen::Vector2d &RobPos, const std::vector<Eigen::Vector3d> &wayPoints){
    int n = wayPoints.size();
    double bestDist = std::numeric_limits<double>::max();
    pursuiteNode node(0, {0.0, 0.0});
    for(int i = 0; i < n - 1; ++i){
        Eigen::Vector2d A = wayPoints[i].head<2>();
        Eigen::Vector2d B = wayPoints[i + 1].head<2>();
        Eigen::Vector2d AR = RobPos - A;
        Eigen::Vector2d AB = B - A;
        double AB_dot = AB.dot(AB);
        if (AB_dot < 1e-9) continue; 
        double t = AR.dot(AB) / AB_dot;
        t = std::clamp(t, 0.0, 1.0);
        Eigen::Vector2d proj = A + t * AB;
        double dist = (RobPos - proj).norm();
        if (dist < bestDist){
            bestDist = dist;
            node = pursuiteNode(i, proj);
        }

    }
    return node;
}


Eigen::Vector2d PurePursuit::findLookAheadPoint(const Eigen::Vector2d &robPos, const std::vector<Eigen::Vector3d> &wayPoints){
    // Handle edge cases
    if (wayPoints.empty()) return robPos;
    if (wayPoints.size() == 1) return wayPoints[0].head<2>();

    pursuiteNode segment = findNearestSegment(robPos, wayPoints);
    int segmentIndex = segment.segmentIndex;
    Eigen::Vector2d proj = segment.projVector;

    Eigen::Vector2d C = wayPoints[segmentIndex + 1].head<2>();
    Eigen::Vector2d v = C - proj;
    double segLength = v.norm();

    if (segLength >= lookAheadDistance) {
        double t = lookAheadDistance / segLength;
        return proj + t * v;
    }

    int n = wayPoints.size();
    double tot = segLength;
    for(int i = segmentIndex + 1; i < n - 1; ++i){
        Eigen::Vector2d A = wayPoints[i].head<2>();
        Eigen::Vector2d B = wayPoints[i + 1].head<2>();
        double dist = (B - A).norm();
        if(dist + tot >= lookAheadDistance){
            double t = (lookAheadDistance - tot) / dist;
            return A + t * (B - A);
        }
        tot += dist;
    }
    return wayPoints.back().head<2>();
}

double PurePursuit::pathRemainingLength(Eigen::Vector2d& pos, const std::vector<Eigen::Vector3d> &wayPoints) {
    if (wayPoints.size() <= 1) {
        return 0.0;
    }

    pursuiteNode p = findNearestSegment(pos, wayPoints);
    int seg = p.segmentIndex;

    if (seg >= wayPoints.size() - 1) {
        return 0.0;
    }

    Eigen::Vector2d proj = p.projVector;
    Eigen::Vector2d next = wayPoints[seg + 1].head<2>();
    double totalDist = (next - proj).norm();

    for (int i = seg + 1; i < wayPoints.size() - 1; ++i) {
        Eigen::Vector2d curr = wayPoints[i].head<2>();
        Eigen::Vector2d next = wayPoints[i + 1].head<2>();
        totalDist += (next - curr).norm();
    }

    return totalDist;
}
