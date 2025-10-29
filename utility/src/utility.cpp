#include "utility.h"
#include <algorithm>
#include <cmath>

Utility::Utility() : config_(Config::getInstance()) {
    // Constructor initializes with reference to Config singleton
}

QPointF Utility::metersToPixels(double mx, double my) const {
    double px = mx * config_.getScale() + config_.getOffsetX();
    double py = my * config_.getScale() + config_.getOffsetY();
    return QPointF(px, py);
}

QPointF Utility::metersToPixels(const Eigen::Vector2d& meters) const {
    return metersToPixels(meters.x(), meters.y());
}

Eigen::Vector2d Utility::pixelsToMeters(int px, int py) const {
    double mx = (px - config_.getOffsetX()) / config_.getScale();
    double my = (py - config_.getOffsetY()) / config_.getScale();
    return Eigen::Vector2d(mx, my);
}

Eigen::Vector2d Utility::pixelsToMeters(const QPointF& pixels) const {
    return pixelsToMeters(static_cast<int>(pixels.x()), static_cast<int>(pixels.y()));
}

double Utility::degToRadian(double angle){
    return angle * M_PI / 180.0;
}

double Utility::wrapAngle(double angle){
    while (angle >= M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

double Utility::radToDegree(double angle){
    return angle * 180.0 / M_PI;
}