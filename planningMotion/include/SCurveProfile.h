#pragma once

#include "config.h"
#include "purePursuit.h"

class SCurveProfile{

public:
    Config &config;
    SCurveProfile();
    void SCurveVelocityProfile(int robotIndex, const std::vector<Eigen::Vector3d> &wayPoints);
private:
    PurePursuit *p;
    bool profileInitialized = false;
    Eigen::Vector3d Calculate(double time);
    void precomputePhaseStart();
    void planSCurve(double S);
    struct Phase{
        double duration;
        double jerk;
    };
    struct PhaseState{
        double a_start;
        double v_start;
        double x_start;
    };
    std::vector<Phase> phases;
    std::vector<PhaseState> phaseStates;
    double t1, t2 = 0, t3, t4 = 0, t5, t6 = 0, t7;
    double t = 0;
    double dt = 0.016;
    double totalDuration = 0;
    
};