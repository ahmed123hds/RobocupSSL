#include "graphics.h"
Graphics::Graphics(QWidget *event):QWidget(event), 
                    config_(Config::getInstance()){
    
    show();
}

void Graphics::transformation(QPainter *p){
    p->setRenderHint(QPainter::Antialiasing);
    p->fillRect(rect(), Qt::green);

    const double w = width();
    const double h = height();
    //p->translate(w / 2.0, h / 2.0);
    const double Wx = config_.WORLD_X;   
    const double Wy = config_.WORLD_Y;   

    const double sx = w / Wx;
    const double sy = h / Wy;
    const double s  = std::min(sx, sy);

    const double offsetX = (w - Wx * s) / 2.0;
    const double offsetY = (h - Wy * s) / 2.0;
    //qDebug() << "Offset x: "<<offsetX<<Qt::endl;
    //qDebug() << "Offset y: "<<offsetY<<Qt::endl;
    p->translate((Wx * s)/2.0 + offsetX, (Wy * s)/2.0 + offsetY);

    p->scale(s, -s);
}

void Graphics::drawField(QPainter *p){
    p->setBrush(Qt::NoBrush);
    double fieldWidth = (config_.WORLD_X / 2.0);
    double fieldHeight = (config_.WORLD_Y / 2.0) - 0.2;
    p->setPen(QPen(Qt::white, 0.03));
    //qDebug() <<"field Width: "<<(fieldWidth + 0.2) * 2.0 + 0.2<<Qt::endl;
    p->drawRect(QRectF(-fieldWidth, -fieldHeight, fieldWidth * 2.0 , fieldHeight * 2.0));
    p->drawEllipse(QPointF(0.0, 0.0), 0.5, 0.5);
    p->drawLine(QPointF(fieldWidth, 0.0), QPointF(-fieldWidth, 0.0));
    p->drawLine(QPointF(0.0, fieldHeight), QPointF(0.0, -fieldHeight));
    p->drawRect(QRectF(-fieldWidth - 0.5, -0.5, 0.5, 1));
    p->drawRect(QRectF(fieldWidth, -0.5, 0.5, 1));
    p->drawArc(QRectF(-fieldWidth - 1, -1, 2, 2), 90 * 16, -180 * 16);
    p->drawArc(QRectF(fieldWidth - 1, -1, 2, 2), 90 * 16, 180 * 16);
}
void Graphics::drawBall(QPainter *p){
    p->setBrush(Qt::blue);
    p->setPen(QPen(Qt::darkBlue, 0.01));
    double r = config_.getBallRadius();
    QPointF pos = QPointF(config_.getBallPosition().x() , config_.getBallPosition().y());
    p->drawEllipse(pos, r,r);
}
void Graphics::drawRobots(QPainter *p){
    double r = config_.getRobotRadius();
    std::vector<Eigen::Vector3d> pos = config_.getRobotPos();
    double line = config_.getRobotLineLength();
    
    for(int i = 0; i < config_.getNumberOfRobots(); i++){
        p->setBrush(QColor(255, 165, 0));
        p->setPen(QPen(QColor(255, 140, 0), 0.01));
        Eigen::Vector3d pi = pos[i];
        QPointF rp = QPointF(pi.x(), pi.y());
        p->drawEllipse(rp, r, r);

        p->setBrush(Qt::NoBrush);
        p->setPen(QPen(Qt::white, 0.01));
        double a = pi.z();
        double lineX = pi.x() + line * cos(a);
        double lineY = pi.y() + line * sin(a);
        p->drawLine(rp, QPointF(lineX, lineY));
    }
    
}
void Graphics::drawTrajectory(QPainter *p) {
    if (!showTrajectory || trajectoryPath.empty()) {
        return;
    }

    // Draw the spline path as a smooth curve
    p->setPen(QPen(QColor(255, 0, 255), 0.02));  // Magenta line
    for (size_t i = 0; i < trajectoryPath.size() - 1; ++i) {
        QPointF p1(trajectoryPath[i].x(), trajectoryPath[i].y());
        QPointF p2(trajectoryPath[i+1].x(), trajectoryPath[i+1].y());
        p->drawLine(p1, p2);
    }

    // Draw waypoints as small circles
    p->setBrush(QColor(255, 255, 0));  // Yellow
    p->setPen(QPen(QColor(200, 200, 0), 0.01));
    for (const auto& wp : trajectoryPath) {
        QPointF point(wp.x(), wp.y());
        p->drawEllipse(point, 0.03, 0.03);
    }
}

void Graphics::drawCrossTrackError(QPainter *p) {
    if (!showTrajectory || trajectoryPath.empty()) {
        return;
    }

    // Get robot position
    std::vector<Eigen::Vector3d> robPos = config_.getRobotPos();
    if (robPos.empty()) {
        return;
    }

    Eigen::Vector2d robotPos = robPos[0].head<2>();
    QPointF robotPoint(robotPos.x(), robotPos.y());

    // Draw closest point on path
    QPointF closestPoint(closestPointOnPath.x(), closestPointOnPath.y());
    p->setBrush(QColor(0, 255, 0));  // Green
    p->setPen(QPen(QColor(0, 200, 0), 0.01));
    p->drawEllipse(closestPoint, 0.04, 0.04);

    // Draw cross-track error line
    p->setPen(QPen(QColor(255, 0, 0), 0.02));  // Red line
    p->drawLine(robotPoint, closestPoint);

    // Calculate and display cross-track error distance
    double crossTrackError = (robotPos - closestPointOnPath).norm();

    // Draw text (you can uncomment if you want to show the value)
    // p->save();
    // p->scale(1, -1);  // Flip text back
    // p->setPen(Qt::white);
    // p->drawText(robotPoint, QString("CTE: %1 m").arg(crossTrackError, 0, 'f', 3));
    // p->restore();
}

void Graphics::paintEvent(QPaintEvent*) {
    QPainter p(this);
    transformation(&p);
    drawField(&p);
    drawTrajectory(&p);
    drawCrossTrackError(&p);
    drawBall(&p);
    drawRobots(&p);
}
