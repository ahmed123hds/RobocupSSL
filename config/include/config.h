#ifndef CONFIG_H
#define CONFIG_H

#include <Eigen/Dense>
#include <vector>

class Config {
private:
    static Config* instance_;

    // Private constructor for Singleton pattern
    Config();

public:
    // Singleton pattern - prevents multiple instances
    static Config& getInstance();

    // Delete copy constructor and assignment operator (C++11)
    Config(const Config&) = delete;
    Config& operator=(const Config&) = delete;

    // Destructor
    ~Config() = default;

    // Field dimensions in meters (const for safety)
    static constexpr double WORLD_X = 9.0;
    static constexpr double WORLD_Y = 6.0;
    
    //Ball mass and Player mass
    static constexpr double ballMass = 0.046;
    static constexpr double robotMass = 2.0;

    //Robot Accleration
    const Eigen::Vector3d robotAcc = {3.0, 3.0, 2.0};
    static constexpr double robMaxVel = 2.5;
    static constexpr double robMaxOmega = 4.0;
    static constexpr double maxAcc = 2.0;
    static constexpr double maxJerk = 1.0;

private:
    double offsetX_ = 0.0;
    double offsetY_ = 0.0;
    double scale_ = 0.0;  
    Eigen::Vector3d ballPosition_{2.0, 0.0, 0.0};
    double ballRadius_ = 0.1;
    double robotRadius = 0.2;
    double robotLineLength = robotRadius * 0.9;
    Eigen::Vector3d ballVel = {0.0, 0.0, 0.0};
    int numberofRobots = 1;
    std::vector<Eigen::Vector3d> robotPos = {
        {0.0,0.0, 0.0},
        {-1.0, 1.0, 0.0},
        {-1.5, -1.5, 0.0},
        {-1.5, 1.5, 0.0},
        {-2.0, -2.0, 0.0},
        {-2.0, 2.0, 0.0}
    };
    
    std::vector<Eigen::Vector3d> robotVel = {
        {0.0,0.0, 0.0},
        {0.0,0.0, 0.0},
        {0.0,0.0, 0.0},
        {0.0,0.0, 0.0},
        {0.0,0.0, 0.0},
        {0.0,0.0, 0.0}
    };

public:
    // Getters (const methods)
    double getOffsetX() const { return offsetX_; }
    double getOffsetY() const { return offsetY_; }
    double getScale() const { return scale_; }
    const Eigen::Vector3d& getBallPosition() const { return ballPosition_; }
    const Eigen::Vector3d& getBallVel() const { return ballVel; }
    double getBallRadius() const { return ballRadius_; }
    int getNumberOfRobots() const { return numberofRobots; }
    const std::vector<Eigen::Vector3d>& getRobotPos() const {return robotPos;}
    const std::vector<Eigen::Vector3d>& getRobotVel() const {return robotVel;}
    double getRobotRadius() const {return robotRadius;}
    double getRobotLineLength() const {return robotLineLength;}
    
    // Setters (with validation)
    void setOffsetX(double offset) { offsetX_ = offset; }
    void setOffsetY(double offset) { offsetY_ = offset; }
    void setScale(double scale);
    void setBallPosition(const Eigen::Vector3d& pos);
    void setBallVel(const Eigen::Vector3d& vel);
    void setBallRadius(double radius);
    void setRobotRadius(double r);
    void setNumberOfRobots(int number);
    void setRobotPos(std::vector<Eigen::Vector3d> &pos);
    void setRobotVel(std::vector<Eigen::Vector3d> &vel);
};

#endif // CONFIG_H
