#pragma once

#include <Eigen/Dense>
#include <vector>
#include <memory>
#include "UDPSocket.h"

// Forward declarations (not needed - will include headers directly)

class GrSimBridge {
public:
    GrSimBridge();
    ~GrSimBridge();

    // Initialize connection
    bool init();

    // Send velocity command to robot
    // vx, vy: m/s, vw: rad/s
    bool sendCommand(int robot_id, bool is_yellow,
                     double vx, double vy, double vw);

    // Receive vision data from SSL-Vision
    bool receiveVision();

    // Get robot position (returns false if robot not found)
    bool getRobotPose(int robot_id, bool is_yellow,
                      Eigen::Vector3d& pose); // x, y, theta

    // Get ball position
    bool getBallPosition(Eigen::Vector2d& pos);

    // Teleport robot to position (x, y in meters, theta in radians)
    // Set turnon=false to disable the robot completely
    bool setRobotPose(int robot_id, bool is_yellow,
                      double x, double y, double theta, bool turnon = true);

private:
    std::unique_ptr<UDPSocket> command_socket_;
    std::unique_ptr<UDPSocket> vision_socket_;

    // Latest vision data
    std::vector<Eigen::Vector3d> yellow_robots_;  // [x, y, theta]
    std::vector<Eigen::Vector3d> blue_robots_;
    std::vector<bool> yellow_robots_detected_;  // Track which robots are actually seen
    std::vector<bool> blue_robots_detected_;
    Eigen::Vector2d ball_pos_;
    bool has_vision_data_;

    // Network configuration
    static constexpr const char* GRSIM_COMMAND_IP = "127.0.0.1";
    static constexpr int GRSIM_COMMAND_PORT = 20011;
    static constexpr int SSL_VISION_PORT = 10006;
};
