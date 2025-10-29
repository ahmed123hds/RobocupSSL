#ifndef GRAPHICS
#define GRAPHICS

#include"config.h"
#include"utility.h"
#include <QApplication>
#include <QWidget>
#include <QPaintEvent>
#include <QPainter>
#include <QColor>
#include <Eigen/Dense>
#include <vector>

class Graphics : public QWidget {
    Q_OBJECT;
public:
    Graphics(QWidget *event = nullptr);
    Config &config_;

    // Trajectory visualization
    std::vector<Eigen::Vector3d> trajectoryPath;
    Eigen::Vector2d closestPointOnPath;
    bool showTrajectory = true;

protected:
    void paintEvent(QPaintEvent *event) override;
private:
    Utility utility_;
    // Draw UI Functions
    void transformation(QPainter *painter);
    void drawBackground(QPainter *painter);
    void drawBall(QPainter *painter);
    void drawRobots(QPainter *painter);
    void drawField(QPainter *painter);
    void drawTrajectory(QPainter *painter);
    void drawCrossTrackError(QPainter *painter);
};
#endif