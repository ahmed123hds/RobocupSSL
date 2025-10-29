#include "config.h"
#include <iostream>
#include <fstream>
#include <stdexcept>

Config* Config::instance_ = nullptr;

Config::Config() {
}

Config& Config::getInstance() {
    if (instance_ == nullptr) {
        instance_ = new Config();
    }
    return *instance_;
}

void Config::setScale(double scale) {
    if (scale <= 0) {
        throw std::invalid_argument("Scale must be positive");
    }
    scale_ = scale;
}

void Config::setBallPosition(const Eigen::Vector3d& pos) {
    // Validate ball position is within field bounds
    if (std::abs(pos.x()) > WORLD_X / 2 || std::abs(pos.y()) > WORLD_Y / 2) {
        std::cout << "Warning: Ball position outside field bounds" << std::endl;
    }
    ballPosition_ = pos;
}

void Config::setBallRadius(double radius) {
    if (radius <= 0) {
        throw std::invalid_argument("Ball radius must be positive");
    }
    ballRadius_ = radius;
}

void Config::setBallVel(const Eigen::Vector3d &vel){
    ballVel = vel;
}

void Config::setNumberOfRobots(int number) {
    if (number < 0) {
        throw std::invalid_argument("Number of robots must be non-negative");
    }

    robotPos.resize(static_cast<size_t>(number), Eigen::Vector3d::Zero());
    robotVel.resize(static_cast<size_t>(number), Eigen::Vector3d::Zero());
}

void Config::setRobotPos(std::vector<Eigen::Vector3d> &pos){
    robotPos = pos;
}

void Config::setRobotVel(std::vector<Eigen::Vector3d> &vel){
    robotVel = vel;
}

void Config::setRobotRadius(double r){
    robotRadius = r;
}
