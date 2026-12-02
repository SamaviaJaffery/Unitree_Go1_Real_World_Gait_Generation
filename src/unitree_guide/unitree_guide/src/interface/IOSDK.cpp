/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#ifdef COMPILE_WITH_REAL_ROBOT

#include "interface/IOSDK.h"
#include "interface/WirelessHandle.h"
#include <cstdlib>
#include <cstring>
#include <stdio.h>

#ifdef ROBOT_TYPE_Go1
IOSDK::IOSDK():_safe(UNITREE_LEGGED_SDK::LeggedType::Aliengo), _udp(UNITREE_LEGGED_SDK::LOWLEVEL, 8090, "192.168.123.10", 8007){
    std::cout << "The control interface for real robot" << std::endl;
    const char *gait = std::getenv("GO1_GAIT");
    _watchCanter = gait && std::strcmp(gait, "canter") == 0;
    _udp.InitCmdData(_lowCmd);
    cmdPanel = new WirelessHandle();

#ifdef COMPILE_WITH_MOVE_BASE
    _pub = _nh.advertise<sensor_msgs::JointState>("/realRobot/joint_states", 20);
    _joint_state.name.resize(12);
    _joint_state.position.resize(12);
    _joint_state.velocity.resize(12);
    _joint_state.effort.resize(12);
#endif  // COMPILE_WITH_MOVE_BASE
}
#endif

#ifdef ROBOT_TYPE_A1
IOSDK::IOSDK():_safe(UNITREE_LEGGED_SDK::LeggedType::Aliengo), _udp(UNITREE_LEGGED_SDK::LOWLEVEL){
    std::cout << "The control interface for real robot" << std::endl;
    _udp.InitCmdData(_lowCmd);
    cmdPanel = new WirelessHandle();

#ifdef COMPILE_WITH_MOVE_BASE
    _pub = _nh.advertise<sensor_msgs::JointState>("/realRobot/joint_states", 20);
    _joint_state.name.resize(12);
    _joint_state.position.resize(12);
    _joint_state.velocity.resize(12);
    _joint_state.effort.resize(12);
#endif  // COMPILE_WITH_MOVE_BASE
}
#endif


void IOSDK::sendRecv(const LowlevelCmd *cmd, LowlevelState *state){
#ifdef ROBOT_TYPE_Go1
    state->go1FeedbackFresh = false;
    const auto previousRecvCount = _udp.udpState.RecvCount;
    _udp.Recv();
    const bool fresh = _udp.udpState.RecvCount != previousRecvCount;
    if (fresh) _udp.GetRecv(_lowState);

    const char *previousFault = _imuWatchdog.fault();
    if (_watchCanter) {
        _imuWatchdog.update(Go1ImuWatchdog::Clock::now(),
                            fresh ? &_lowState.imu.quaternion : nullptr,
                            fresh ? &_lowState.imu.gyroscope : nullptr);
    }
    const bool allowControl = !_watchCanter || _imuWatchdog.ready();
#endif

    for(int i(0); i < 12; ++i){
#ifdef ROBOT_TYPE_Go1
        if (!allowControl) {
            auto &motor = _lowCmd.motorCmd[i];
            motor.mode = 10;
            motor.q = motor.dq = motor.Kp = motor.tau = 0;
            motor.Kd = 3;
            continue;
        }
#endif
        _lowCmd.motorCmd[i].mode = cmd->motorCmd[i].mode;
        _lowCmd.motorCmd[i].q    = cmd->motorCmd[i].q;
        _lowCmd.motorCmd[i].dq   = cmd->motorCmd[i].dq;
        _lowCmd.motorCmd[i].Kp   = cmd->motorCmd[i].Kp;
        _lowCmd.motorCmd[i].Kd   = cmd->motorCmd[i].Kd;
        _lowCmd.motorCmd[i].tau  = cmd->motorCmd[i].tau;
    }
    
    _udp.SetSend(_lowCmd);
    _udp.Send();

#ifdef ROBOT_TYPE_Go1
    if (!allowControl) {
        if (!previousFault && _imuWatchdog.fault()) {
            std::cerr << "Go1 IMU watchdog: " << _imuWatchdog.fault()
                      << ". Passive damping latched until controller restart." << std::endl;
        }
        state->userCmd = _imuWatchdog.fault() ? UserCommand::L2_B : UserCommand::NONE;
        state->userValue.setZero();
        return;
    }
    if (!_reportedReady) {
        if (!fresh && !_watchCanter) {
            state->userCmd = UserCommand::NONE;
            return;
        }
        _reportedReady = true;
        std::cout << "Go1 feedback received. Remote L2+A requests fixed stand." << std::endl;
    }
    if (fresh) {
        state->go1FootForce = _lowState.footForce;
        state->go1FootForceEstimate = _lowState.footForceEst;
        state->go1FeedbackTick = _lowState.tick;
        state->go1FeedbackAvailable = true;
        state->go1FeedbackFresh = true;
    }
#else
    _udp.Recv();
    _udp.GetRecv(_lowState);
#endif

    for(int i(0); i < 12; ++i){
        state->motorState[i].q = _lowState.motorState[i].q;
        state->motorState[i].dq = _lowState.motorState[i].dq;
        state->motorState[i].ddq = _lowState.motorState[i].ddq;
        state->motorState[i].tauEst = _lowState.motorState[i].tauEst;
        state->motorState[i].mode = _lowState.motorState[i].mode;
    }

    for(int i(0); i < 3; ++i){
        state->imu.quaternion[i] = _lowState.imu.quaternion[i];
        state->imu.gyroscope[i]  = _lowState.imu.gyroscope[i];
        state->imu.accelerometer[i] = _lowState.imu.accelerometer[i];
    }
    state->imu.quaternion[3] = _lowState.imu.quaternion[3];

    cmdPanel->receiveHandle(&_lowState);
    state->userCmd = cmdPanel->getUserCmd();
    state->userValue = cmdPanel->getUserValue();

#ifdef COMPILE_WITH_MOVE_BASE
    _joint_state.header.stamp = ros::Time::now();
    _joint_state.name = {"FR_hip_joint", "FR_thigh_joint", "FR_calf_joint", 
                         "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",  
                         "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint", 
                         "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"};
    for(int i(0); i<12; ++i){
        _joint_state.position[i] = state->motorState[i].q;
        _joint_state.velocity[i] = state->motorState[i].dq;
        _joint_state.effort[i]   = state->motorState[i].tauEst;
    }

    _pub.publish(_joint_state);
#endif  // COMPILE_WITH_MOVE_BASE
}

#endif  // COMPILE_WITH_REAL_ROBOT
