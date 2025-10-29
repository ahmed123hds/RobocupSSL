#include "Demo.h"
#include "utility.h"
#include <algorithm>
#include <cmath>
#include <QDebug>

Demo::Demo(QWidget* parent)
    :Graphics(parent) {
    timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, &Demo::updateUI);
    timer->start(16); // 60 Hz
}

void Demo::keyPressEvent(QKeyEvent* e) {
    keys[e->key()] = true;
    //QWidget::keyPressEvent(e);
}

void Demo::keyReleaseEvent(QKeyEvent* e) {
    keys[e->key()] = false;
    //QWidget::keyReleaseEvent(e);
}

void Demo::tick(){
// Get robot state from inherited config
    std::vector<Eigen::Vector3d> robPos = config_.getRobotPos();
    std::vector<Eigen::Vector3d> robVel = config_.getRobotVel();
    const Eigen::Vector3d robAcc = config_.robotAcc;
    double c = cos(robPos[0].z());
    double s = sin(robPos[0].z());

    if (robPos.empty() || robVel.empty()) {
        return;
    }

    // Simple keyboard input
    if (keys[Qt::Key_W]){
        robVel[0].x() += robAcc.x() * dt * c;
        robVel[0].y() += robAcc.y() * dt * s;
    }
    if (keys[Qt::Key_S]){
        robVel[0].x() -= robAcc.x() * dt * c;
        robVel[0].y() -= robAcc.y() * dt * s;
    }
    if (keys[Qt::Key_A]){
        robVel[0].x() -= robAcc.x() * dt * s;
        robVel[0].y() += robAcc.y() * dt * c;
    }
    if (keys[Qt::Key_D]){
        robVel[0].x() += robAcc.x() * dt * s;
        robVel[0].y() -= robAcc.y() * dt * c;
    }
    if(keys[Qt::Key_Q]){
        robVel[0].z() = Utility::wrapAngle(robVel[0].z() + robAcc.z() * dt);
    }
    if(keys[Qt::Key_E]){
        robVel[0].z() = Utility::wrapAngle(robVel[0].z() - robAcc.z() * dt);
    }
    // Clamp velocity
    double speed = robVel[0].head<2>().norm();
    if (speed > vmax) {
        robVel[0].head<2>() *= (vmax / speed);
    }
    if(std::abs(robVel[0].z()) > 3.0){
        robVel[0].z() = (robVel[0].z() > 0 ? 1 : -1) * 3.0;
    }
    // Update position
    robPos[0] += robVel[0] * dt;

    // Simple damping
    robVel[0] *= beta;

    // Update config
    config_.setRobotPos(robPos);
    config_.setRobotVel(robVel);
}
void Demo::updateUI() {
    tick();      // Move robot first
    Collision c;
    c.update();  // Then check collisions on new positions
    // Update graphics (this widget itself)
    update();
}
