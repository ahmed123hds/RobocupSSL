#include"kinematics.h"

Kinematics::Kinematics():config(Config::getInstance()){
    
}
Eigen::Vector3d Kinematics::worldToBody(const Eigen::Vector3d &wVel, double yaw){
    Eigen::Vector3d bVel(0.0, 0.0, wVel.z());
    double c = cos(yaw) , s = sin(yaw);
    bVel[0] = c * wVel.x() + s * wVel.y();
    bVel[1] = -s * wVel.x() + c * wVel.y();
    return bVel;
}
Eigen::Vector3d Kinematics::bodyToWorld(const Eigen::Vector3d &bVel, double yaw){
    Eigen::Vector3d wVel(0.0, 0.0, bVel.z());
    double c = cos(yaw), s = sin(yaw);
    wVel[0] = c * bVel.x() - s * bVel.y();
    wVel[1] = s * bVel.x() + c * bVel.y();
    return wVel;
}
Eigen::Vector4d Kinematics::inverseKinematics(const Eigen::Vector3d &bVel, double yaw){
    Eigen::Vector4d whSp(0.0, 0.0, 0.0, 0.0);
    double r = config.getRobotRadius();
    double vx = bVel.x() , vy = bVel.y(), omega = bVel.z();
    whSp[0] = vx - vy - r * omega;
    whSp[1] = vx + vy + r * omega;
    whSp[2] = vx + vy - r * omega;
    whSp[3] = vx - vy + r * omega;
    return whSp;
}