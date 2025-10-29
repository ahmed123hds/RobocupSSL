#include "PathRefiner.h"
#include <cmath>
#include <iostream>

double PathRefiner::calculateCornerSharpness(
    const Eigen::Vector3d& p0,
    const Eigen::Vector3d& p1,
    const Eigen::Vector3d& p2
) {
    // Get vectors from middle point to neighbors
    Eigen::Vector2d v1 = (p0.head<2>() - p1.head<2>()).normalized();
    Eigen::Vector2d v2 = (p2.head<2>() - p1.head<2>()).normalized();

    // Dot product gives cos(angle)
    // cos(0°) = 1 (straight line)
    // cos(90°) = 0 (right angle)
    // cos(180°) = -1 (U-turn)
    double cosAngle = v1.dot(v2);

    return cosAngle;
}

void PathRefiner::addIntermediatePoints(
    std::vector<Eigen::Vector3d>& result,
    const Eigen::Vector3d& start,
    const Eigen::Vector3d& end,
    double spacing
) {
    Eigen::Vector2d diff = end.head<2>() - start.head<2>();
    double distance = diff.norm();

    if (distance < spacing) {
        // Too close, just add the end point
        return;
    }

    // Calculate number of intermediate points
    int numPoints = std::max(1, (int)(distance / spacing));

    for (int i = 1; i <= numPoints; ++i) {
        double t = (double)i / (numPoints + 1);
        Eigen::Vector3d intermediate = start + t * (end - start);
        result.push_back(intermediate);
    }
}

std::vector<Eigen::Vector3d> PathRefiner::refineWaypoints(
    const std::vector<Eigen::Vector3d>& waypoints,
    double cornerThreshold,
    double cornerDensity,
    double straightDensity
) {
    if (waypoints.size() < 2) {
        return waypoints;
    }

    std::vector<Eigen::Vector3d> refined;
    refined.push_back(waypoints[0]);  // Always add first waypoint

    for (size_t i = 0; i < waypoints.size() - 1; ++i) {
        bool isCorner = false;
        double spacing = straightDensity;

        // Check if current segment is near a corner
        if (i > 0 && i < waypoints.size() - 1) {
            // Calculate sharpness at waypoint[i]
            double sharpness = calculateCornerSharpness(
                waypoints[i-1],
                waypoints[i],
                waypoints[i+1]
            );

            // If dot product < threshold, it's a sharp corner
            // Example: threshold 0.7 means angles > 45°
            if (sharpness < cornerThreshold) {
                isCorner = true;
                spacing = cornerDensity;

                std::cout << "[PathRefiner] Corner detected at waypoint " << i
                          << " (cos(angle) = " << sharpness << ")" << std::endl;
            }
        }

        // Also check next waypoint for corners
        if (i < waypoints.size() - 2) {
            double nextSharpness = calculateCornerSharpness(
                waypoints[i],
                waypoints[i+1],
                waypoints[i+2]
            );

            if (nextSharpness < cornerThreshold) {
                isCorner = true;
                spacing = std::min(spacing, cornerDensity);
            }
        }

        // Add intermediate points with adaptive spacing
        addIntermediatePoints(refined, waypoints[i], waypoints[i+1], spacing);
        refined.push_back(waypoints[i+1]);
    }

    std::cout << "[PathRefiner] Refined " << waypoints.size()
              << " waypoints to " << refined.size() << " waypoints" << std::endl;

    return refined;
}
