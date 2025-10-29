#pragma once
#include "config.h"
#include "graphics.h"
#include "collision.h"
#include <QTimer>
#include <QKeyEvent>
#include <Eigen/Dense>

class Demo : public Graphics {
    Q_OBJECT
public:
    Demo(QWidget* parent = nullptr);

protected:
    void keyPressEvent(QKeyEvent* e) override;
    void keyReleaseEvent(QKeyEvent* e) override;

private slots:
    void tick();
    void updateUI();

private:
    QTimer* timer = nullptr;

    static constexpr double dt = 1.0 / 60.0;  // 60 Hz
    static constexpr double vmax = 4.0;       // m/s
    static constexpr double beta = 0.98;      // damping

    bool keys[512] = {false};  // Simple key array
};
