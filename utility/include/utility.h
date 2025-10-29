#ifndef UTILITY_H
#define UTILITY_H

#include "config.h"
#include <QPointF>
#include <Eigen/Dense>

class Utility {
private:
    // Reference to the singleton Config instance
    Config& config_;

public:
    // Constructor gets reference to Config singleton
    Utility();

    // Destructor
    ~Utility() = default;

    // Delete copy constructor and assignment (if you want singleton-like behavior)
    Utility(const Utility&) = delete;
    Utility& operator=(const Utility&) = delete;

    // Conversion methods
    QPointF metersToPixels(double mx, double my) const;
    QPointF metersToPixels(const Eigen::Vector2d& meters) const;

    Eigen::Vector2d pixelsToMeters(int px, int py) const;
    Eigen::Vector2d pixelsToMeters(const QPointF& pixels) const;

    double degToRadian(double angle);
    static double wrapAngle(double angle);
    double radToDegree(double angle);
};

#endif // UTILITY_H