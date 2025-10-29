#include "collision.h"
#include <iostream>
Collision::Collision(): config_(Config::getInstance()){

}

bool Collision::checkBallRobotCollisions(){
    auto robotPos = config_.getRobotPos();
    auto robVel   = config_.getRobotVel();
    Eigen::Vector3d ballPos = config_.getBallPosition();
    Eigen::Vector3d ballVel = config_.getBallVel();

    const double robRadius = config_.getRobotRadius();
    const double ballRadius = config_.getBallRadius();
    const int tr = config_.getNumberOfRobots();
    const double dt = 0.016;

    bool hit = false;

    for (int i = 0; i < tr; ++i) {
        Eigen::Vector3d cPos = robotPos[i];
        double tbd = robRadius + ballRadius;

        if ( (ballPos.head<2>() - cPos.head<2>()).squaredNorm() <= tbd * tbd ) {
            // Extract 2D positions and velocities
            Eigen::Vector2d robotPos2D = robotPos[i].head<2>();
            Eigen::Vector2d ballPos2D = ballPos.head<2>();
            Eigen::Vector2d robotVel2D = robVel[i].head<2>();
            Eigen::Vector2d ballVel2D = ballVel.head<2>();

            auto tup = resolveCollision2D(robotPos2D, ballPos2D, robotVel2D, ballVel2D,
                                          config_.robotMass, config_.ballMass,
                                          robRadius, ballRadius);

            // Update only X,Y positions and velocities after collision
            robotPos[i].head<2>() = tup[0];  // Position separation from collision
            ballPos.head<2>()     = tup[1];  // Position separation from collision
            robVel[i].head<2>()   = tup[2];  // New velocity after impulse
            ballVel.head<2>()     = tup[3];  // New velocity after impulse
            // Note: robotPos[i].z() and robVel[i].z() remain unchanged

            // Integrate positions using post-collision velocities
            robotPos[i].head<2>() += robVel[i].head<2>() * dt;
            ballPos.head<2>() += ballVel.head<2>() * dt;

            hit = true;
        }
    }

    config_.setRobotPos(robotPos);
    config_.setRobotVel(robVel);
    config_.setBallPosition(ballPos);
    config_.setBallVel(ballVel);
    return hit;
}

bool Collision::checkRobotRobotCollisions(){
    auto robotPos = config_.getRobotPos();
    auto robVel   = config_.getRobotVel();

    const double robRadius = config_.getRobotRadius();
    const int tr = config_.getNumberOfRobots();
    const double dt = 0.016;

    bool hit = false;
    const double tpd = 2.0 * robRadius;

    for (int i = 0; i < tr; ++i) {
        for (int j = i + 1; j < tr; ++j) {
            Eigen::Vector3d cPos = robotPos[i];
            Eigen::Vector3d lPos = robotPos[j];
            
            if ( (cPos.head<2>() - lPos.head<2>()).squaredNorm() <= tpd * tpd ) {
                //std::cout << "Collision Occurred!" << std::endl;

                // Extract 2D positions and velocities
                Eigen::Vector2d robotPos2D_i = robotPos[i].head<2>();
                Eigen::Vector2d robotPos2D_j = robotPos[j].head<2>();
                Eigen::Vector2d robotVel2D_i = robVel[i].head<2>();
                Eigen::Vector2d robotVel2D_j = robVel[j].head<2>();

                auto tup = resolveCollision2D(robotPos2D_i, robotPos2D_j, robotVel2D_i, robotVel2D_j,
                                              config_.robotMass, config_.robotMass,
                                              robRadius, robRadius);

                // Update only X,Y positions and velocities after collision
                robotPos[i].head<2>() = tup[0];  // Position separation from collision
                robotPos[j].head<2>() = tup[1];  // Position separation from collision
                robVel[i].head<2>()   = tup[2];  // New velocity after impulse
                robVel[j].head<2>()   = tup[3];  // New velocity after impulse
                // Note: robotPos[i].z() and robVel[i].z() remain unchanged

                // Integrate positions using post-collision velocities
                robotPos[i].head<2>() += robVel[i].head<2>() * dt;
                robotPos[j].head<2>() += robVel[j].head<2>() * dt;

                hit = true;
            }
        }
    }

    config_.setRobotPos(robotPos);
    config_.setRobotVel(robVel);
    return hit;
}



std::vector<Eigen::Vector2d> Collision::resolveCollision2D(
    Eigen::Vector2d &A, Eigen::Vector2d &B,
    Eigen::Vector2d &vel1, Eigen::Vector2d &vel2,
    double m1, double m2, double r1, double r2)
{
    const double e = 0.1;
    const double percent = 0.8;
    const double eps = 1e-9;

    Eigen::Vector2d delta = B - A;
    double d = delta.norm();
    double penetration = r1 + r2 - d;
    if (penetration <= 0) return {A, B, vel1, vel2};

    Eigen::Vector2d n = (d > eps) ? (delta / d) : Eigen::Vector2d(1, 0);

    const double invM1 = 1.0 / m1;
    const double invM2 = 1.0 / m2;
    const double totalInvMass = invM1 + invM2;

    Eigen::Vector2d corr = penetration * percent * n;
    A -= corr * (invM1 / totalInvMass);
    B += corr * (invM2 / totalInvMass);

    Eigen::Vector2d rel = vel1 - vel2;
    double relVel = rel.dot(n);
    if (relVel > 0) return {A, B, vel1, vel2};

    double j = -(1.0 + e) * relVel / (invM1 + invM2);
    Eigen::Vector2d J = j * n;
    vel1 += J * invM1;
    vel2 -= J * invM2;

    return {A, B, vel1, vel2};
}


void Collision::update(){
    // Check for ball-robot collisions (handles position updates internally)
    checkBallRobotCollisions();

    // Check for robot-robot collisions (handles position updates internally)
    checkRobotRobotCollisions();

    // Note: Position updates are now handled inside each collision check
    // Only the colliding objects get their positions updated
}