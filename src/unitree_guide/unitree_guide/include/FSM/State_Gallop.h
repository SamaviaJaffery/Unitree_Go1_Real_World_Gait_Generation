
/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
 Simulation-only gallop controller extensions.
**********************************************************************/

#ifndef GALLOP_H
#define GALLOP_H

#include "FSM/FSMState.h"
#include "control/ContactForceOptimizer.h"
#include "Gait/GaitGenerator.h"

class State_Gallop : public FSMState {

public:
    explicit State_Gallop(CtrlComponents *ctrlComp);
    ~State_Gallop();

    void enter() override;
    void run() override;
    void exit() override;
    FSMStateName checkChange() override;

#ifdef COMPILE_WITH_SIMULATION
    void updateGallopWave();
#endif

private:

    void fail(const char *stage);

    void footTrajectory();
    Vec6 bodyWrench();

    void allocateForces(const Vec6 &wrench);
    void jointTargets();
    void applyJointControl();
    void updateComState();
    void updateRotaryGallopPhase();

    Vec3 _comBody = Vec3::Zero();
    Vec3 _comPosition = Vec3::Zero();
    Vec3 _comVelocity = Vec3::Zero();

    Mat3 _inertia = Mat3::Identity();
    double _mass = 12;

    enum class Stage {
        Waiting,
        Settling,
        Running
    };

    bool active() const {
        return _stage == Stage::Running;
    }

    Stage _stage = Stage::Waiting;

    bool _fault = false;
    bool _requested = false;

    long long _lastTick = 0;
    long long _stageEpoch = 0;

    double _dt = .002;
    double _phaseTime = 0;

    // ------------------------------------------------------------
    // Right-lead rotary gallop
    // Leg order: FR, FL, RR, RL.
    // Footfall sequence: RL -> RR -> FL -> FR.
    // ------------------------------------------------------------

    const double _period = .40;

    // Retained for compatibility with the existing GaitGenerator.
    const double _duty = .60;

    // Touchdown times expressed as fractions of the gait period.
    const Vec4 _bias = Vec4(
        .48,    // FR: leading foreleg
        .34,    // FL: following foreleg
        .12,    // RR: following hindleg
        .00     // RL: first hindleg
    );

    // Independent stance durations, as fractions of period.
    const Vec4 _stanceFraction = Vec4(
        .28,    // FR
        .28,    // FL
        .36,    // RR
        .36     // RL
    );

    // Body configuration.
    const double _height = .34;
    const double _clearance = .050;

    // Exaggerated galloping extension.
    const double _rearReach = .180;
    const double _frontReach = .240;

    // Higher hoof clearance.
    const double _rearClearance = .085;
    const double _frontClearance = .105;

    // Body trajectory.
    const double _bodyKpX = 23.;
    const double _bodyKdX = 9.;

    const double _bodyKpY = 50.;
    const double _bodyKdY = 12.;

    const double _bodyKpZ = 150.;
    const double _bodyKdZ = 20.;
    WaveGenerator _gaitWave;
    GaitGenerator _gait;

    Vec3 _position = Vec3::Zero();
    Vec3 _velocity = Vec3::Zero();
    Vec3 _reference = Vec3::Zero();

    Vec3 _command = Vec3::Zero();

    RotMat _R = RotMat::Identity();
    RotMat _R0 = RotMat::Identity();

    Vec34 _feet = Vec34::Zero();
    Vec34 _feetVel = Vec34::Zero();

    std::array<Mat3, 4> _jacobians;

    ContactForceOptimizer _optimizer;

    Vec12 _tau = Vec12::Zero();
    Vec12 _qGoal = Vec12::Zero();
    Vec12 _qdGoal = Vec12::Zero();
};

#endif
