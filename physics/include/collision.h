#ifndef COLLISION
#define COLLISION

#include"config.h"
#include<vector>
class Collision{

private:
    Config &config_;

public:
    Collision();

    // Separated collision detection methods
    bool checkBallRobotCollisions();    // Updates only ball and colliding robot
    bool checkRobotRobotCollisions();   // Updates only colliding robots

    // Main update method
    void update();

    // 2D Collision resolution helper (only X,Y - no omega/theta)
    std::vector<Eigen::Vector2d> resolveCollision2D(Eigen::Vector2d &A, Eigen::Vector2d &B,
                                                    Eigen::Vector2d &vel1, Eigen::Vector2d &vel2,
                                                    double m1, double m2, double r1, double r2);
};
#endif