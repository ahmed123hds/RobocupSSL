#include "GrSimBridge.h"

#include <chrono>
#include <iostream>

#include "grSim_Commands.pb.h"
#include "grSim_Packet.pb.h"
#include "ssl_vision_wrapper.pb.h"

GrSimBridge::GrSimBridge() : has_vision_data_(false) {
  command_socket_ = std::make_unique<UDPSocket>();
  vision_socket_ = std::make_unique<UDPSocket>();

  yellow_robots_.resize(16);  // SSL allows up to 16 robots
  blue_robots_.resize(16);
  yellow_robots_detected_.resize(16, false);
  blue_robots_detected_.resize(16, false);
}

GrSimBridge::~GrSimBridge() {}

bool GrSimBridge::init() {
  std::cout << "[GrSimBridge] Initializing..." << std::endl;

  // Bind vision socket to receive SSL-Vision data
  if (!vision_socket_->bind(SSL_VISION_PORT)) {
    std::cerr << "[GrSimBridge] Failed to bind vision socket to port "
              << SSL_VISION_PORT << std::endl;
    return false;
  }

  std::cout << "[GrSimBridge] Listening for SSL-Vision on port "
            << SSL_VISION_PORT << std::endl;
  std::cout << "[GrSimBridge] Sending commands to " << GRSIM_COMMAND_IP << ":"
            << GRSIM_COMMAND_PORT << std::endl;

  return true;
}

bool GrSimBridge::sendCommand(int robot_id, bool is_yellow, double vx,
                              double vy, double vw) {
  grSim_Packet packet;
  grSim_Commands* commands = packet.mutable_commands();

  // Set timestamp
  auto now = std::chrono::system_clock::now();
  auto duration = now.time_since_epoch();
  double timestamp = std::chrono::duration<double>(duration).count();
  commands->set_timestamp(timestamp);
  commands->set_isteamyellow(is_yellow);

  // Add robot command
  grSim_Robot_Command* robot_cmd = commands->add_robot_commands();
  robot_cmd->set_id(robot_id);
  robot_cmd->set_kickspeedx(0.0);
  robot_cmd->set_kickspeedz(0.0);
  robot_cmd->set_veltangent(vx);  // Forward velocity
  robot_cmd->set_velnormal(vy);   // Sideways velocity
  robot_cmd->set_velangular(vw);  // Angular velocity
  robot_cmd->set_spinner(false);
  robot_cmd->set_wheelsspeed(false);

  // Serialize and send
  std::string data;
  if (!packet.SerializeToString(&data)) {
    std::cerr << "[GrSimBridge] Failed to serialize command" << std::endl;
    return false;
  }

  return command_socket_->send(data, GRSIM_COMMAND_IP, GRSIM_COMMAND_PORT);
}

bool GrSimBridge::receiveVision() {
  std::string data;
  if (!vision_socket_->receive(data,
                               60)) {  // 50ms timeout to handle frame jitter
    return false;
  }

  SSL_WrapperPacket vision_packet;
  if (!vision_packet.ParseFromString(data)) {
    std::cerr << "[GrSimBridge] Failed to parse vision packet" << std::endl;
    return false;
  }

  if (!vision_packet.has_detection()) {
    return false;
  }

  const SSL_DetectionFrame& detection = vision_packet.detection();

  // Clear detection flags
  std::fill(yellow_robots_detected_.begin(), yellow_robots_detected_.end(),
            false);
  std::fill(blue_robots_detected_.begin(), blue_robots_detected_.end(), false);

  // Parse yellow robots
  for (int i = 0; i < detection.robots_yellow_size(); ++i) {
    const SSL_DetectionRobot& robot = detection.robots_yellow(i);
    int id = robot.robot_id();
    if (id >= 0 && id < (int)yellow_robots_.size()) {
      yellow_robots_[id].x() = robot.x() / 1000.0;
      yellow_robots_[id].y() = robot.y() / 1000.0;
      yellow_robots_[id].z() =
          robot.has_orientation() ? robot.orientation() : 0.0;
      yellow_robots_detected_[id] = true;
    }
  }

  // Parse blue robots
  for (int i = 0; i < detection.robots_blue_size(); ++i) {
    const SSL_DetectionRobot& robot = detection.robots_blue(i);
    int id = robot.robot_id();
    if (id >= 0 && id < (int)blue_robots_.size()) {
      blue_robots_[id].x() = robot.x() / 1000.0;
      blue_robots_[id].y() = robot.y() / 1000.0;
      blue_robots_[id].z() =
          robot.has_orientation() ? robot.orientation() : 0.0;
      blue_robots_detected_[id] = true;

      std::cout << "[Vision Raw] Blue robot " << id
                << " - x: " << blue_robots_[id].x()
                << " y: " << blue_robots_[id].y()
                << " theta: " << blue_robots_[id].z() << std::endl;
    }
  }

  // Parse ball
  if (detection.balls_size() > 0) {
    const SSL_DetectionBall& ball = detection.balls(0);
    ball_pos_.x() = ball.x() / 1000.0;
    ball_pos_.y() = ball.y() / 1000.0;
  }

  has_vision_data_ = true;
  return true;
}

bool GrSimBridge::getRobotPose(int robot_id, bool is_yellow,
                               Eigen::Vector3d& pose) {
  if (!has_vision_data_) {
    return false;
  }

  const auto& robots = is_yellow ? yellow_robots_ : blue_robots_;
  const auto& detected =
      is_yellow ? yellow_robots_detected_ : blue_robots_detected_;
  const auto& other_robots = is_yellow ? blue_robots_ : yellow_robots_;
  const auto& other_detected =
      is_yellow ? blue_robots_detected_ : yellow_robots_detected_;

  if (robot_id < 0 || robot_id >= (int)robots.size()) {
    return false;
  }

  // Only return true if the robot was actually detected in the latest frame
  if (!detected[robot_id]) {
    if (other_detected[robot_id]) {
      pose = other_robots[robot_id];
      std::cerr << "[GrSimBridge] Warning: Robot ID " << robot_id
                << " reported on the opposite color stream. "
                << "Check team selection (expected "
                << (is_yellow ? "yellow" : "blue") << ")." << std::endl;
      return true;
    }
    return false;
  }

  pose = robots[robot_id];
  return true;
}

bool GrSimBridge::getBallPosition(Eigen::Vector2d& pos) {
  if (!has_vision_data_) {
    return false;
  }

  pos = ball_pos_;
  return true;
}

bool GrSimBridge::setRobotPose(int robot_id, bool is_yellow, double x, double y,
                               double theta, bool turnon) {
  if (turnon) {
    std::cout << "[GrSimBridge] Setting robot " << robot_id
              << (is_yellow ? " (yellow)" : " (blue)") << " to position: (" << x
              << ", " << y << ", " << theta << ")" << std::endl;
  } else {
    std::cout << "[GrSimBridge] Turning off robot " << robot_id
              << (is_yellow ? " (yellow)" : " (blue)") << std::endl;
  }

  grSim_Packet packet;
  grSim_Replacement* replacement = packet.mutable_replacement();

  // Add robot replacement
  grSim_RobotReplacement* robot_replacement = replacement->add_robots();
  robot_replacement->set_id(robot_id);
  robot_replacement->set_yellowteam(is_yellow);
  robot_replacement->set_x(x);
  robot_replacement->set_y(y);
  robot_replacement->set_dir(theta);
  robot_replacement->set_turnon(turnon);

  // Serialize and send
  std::string data;
  if (!packet.SerializeToString(&data)) {
    std::cerr << "[GrSimBridge] Failed to serialize replacement packet"
              << std::endl;
    return false;
  }

  return command_socket_->send(data, GRSIM_COMMAND_IP, GRSIM_COMMAND_PORT);
}
