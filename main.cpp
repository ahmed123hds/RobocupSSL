#include "Demo.h"
#include "TrajactoryDemo.h"
#include "BrakeTest.h"
#include <QApplication>
int main(int argc, char *argv[]){
    QApplication app(argc, argv);

    // Use BrakeTest to test active braking
    BrakeTest demo;
    demo.resize(900, 600);
    return app.exec();
}
