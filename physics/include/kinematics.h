#pragma once
#include "config.h"

class Kinematics{

private:
    Config &config;
public:
    Kinematics();
    Eigen::Vector3d worldToBody(const Eigen::Vector3d &wVel, double yaw);
    Eigen::Vector3d bodyToWorld(const Eigen::Vector3d &bVel, double yaw);
    Eigen::Vector4d inverseKinematics(const Eigen::Vector3d &bVel, double yaw);
};