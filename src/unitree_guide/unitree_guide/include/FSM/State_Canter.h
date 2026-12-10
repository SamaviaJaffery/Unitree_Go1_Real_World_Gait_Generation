/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
 Experimental canter controller extensions.
***********************************************************************/
#ifndef CANTER_H
#define CANTER_H

#include "FSM/FSMState.h"
#include "control/ContactForceOptimizer.h"
#include "Gait/CanterStartupSupport.h"
#include "Gait/CanterSupportTransfer.h"
#include "Gait/GaitGenerator.h"
#include <string>
#include <vector>

// Experimental canter controller.
class State_Canter : public FSMState {

  public:
    explicit State_Canter(CtrlComponents *ctrlComp);
    ~State_Canter();
    void enter() override;
    void run() override;
    void exit() override;
    FSMStateName checkChange() override;
    void updateCanterWave();

private:
    void fail(const char *stage);
    void footTrajectory();
    double startupUnloadBlend(int leg) const;
    void updateSupportTransfer();
    void beginHardwareCycle();
    bool readyForNextHardwareCycle();
    Vec6 bodyWrench();
    void allocateForces(const Vec6 &wrench);
    void jointTargets();
    void applyJointControl();
    void updateComState();
    void recordDiagnostic();
    std::string _diagnosticPath;
    std::vector<std::array<double, 173>> _diagnosticRows;
    Vec4 _diagnosticForwardForceByLeg = Vec4::Zero();
    Vec6 _diagnosticRequestedWrench = Vec6::Zero();
    Vec6 _diagnosticAllocatedWrench = Vec6::Zero();
    Vec34 _diagnosticIkInput = Vec34::Zero();
    size_t _diagnosticCount = 0;
    long long _diagnosticStart = 0, _diagnosticPrevious = 0;
    unsigned int _diagnosticSegment = 0;
    Vec4 _allocatedSupportForceZ = Vec4::Zero();
    bool _supportForceAllocated = false;

    Vec3 _comBody = Vec3::Zero();
    Vec3 _comPosition = Vec3::Zero(), _comVelocity = Vec3::Zero();
    Mat3 _inertia = Mat3::Identity();
    double _mass = 12;
    
    enum class Stage { Waiting, Settling, Running };
    bool hardware() const { return _ctrlComp->ctrlPlatform == CtrlPlatform::REALROBOT; }
    bool active() const { return _stage == Stage::Running; }
    Stage _stage = Stage::Waiting;
    bool _fault = false, _requested = false;
    long long _lastTick = 0, _stageEpoch = 0;
    double _dt = .002, _phaseTime = 0;
    CanterStartupSupport _startupSupport;
    LowlevelCmd _standCommand;
    double _torqueBlend = 0, _settledTime = 0;
    Vec4 _unloadStartForceZ = Vec4::Zero();
    Vec34 _unloadStartFeet = Vec34::Zero();
    double _rearRightForceAtTouchdown = 5;
    CanterSupportTransfer _supportTransfer;
    bool _frontLeftSupportFeasible = false;
    bool _transferBodyStable = false;
    bool _transferRearTargetHeld = false;
    bool _hardwareCycleRepeated = false;
    bool _limitFrontLeftInward = false;
    bool _widenFrontLeftSwing = false;
    double _frontLeftLiftoffLateral = 0.;
    double _startingLateralPosition = 0.;
    Vec4 _transferStartForceZ = Vec4::Zero();
    Vec34 _transferStartFeet = Vec34::Zero();
    Vec3 _transferRearTarget = Vec3::Zero();

    // Leg order throughout: FR, FL, RR, RL.
    const double _period, _duty = .52, _lead = .30;
    const double _height = .34, _clearance = .080;
    bool _trial80mm = false;
    Vec4 _bias = Vec4(.15, .30, 0, .15);
    // Dedicated durations for the reused trajectory planner; shared gait timing is untouched.
    WaveGenerator _gaitWave;
    GaitGenerator _gait;
    
    Vec3 _position = Vec3::Zero(), _velocity = Vec3::Zero(), _reference = Vec3::Zero();
    Vec3 _command = Vec3::Zero();
    
    RotMat _R = RotMat::Identity(), _R0 = RotMat::Identity();
    
    Vec34 _feet = Vec34::Zero(), _feetVel = Vec34::Zero();
    
    std::array<Mat3, 4> _jacobians;
    ContactForceOptimizer _optimizer;
    Vec12 _tau = Vec12::Zero(), _qGoal = Vec12::Zero(), _qdGoal = Vec12::Zero();
    Vec12 _rawQdGoal = Vec12::Zero();
};
#endif
