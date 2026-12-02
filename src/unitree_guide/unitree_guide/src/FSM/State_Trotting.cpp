/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "FSM/State_Trotting.h"
#include <iomanip>
#include <cstdlib>
#include <fstream>
#include "common/timeMarker.h"

State_Trotting::State_Trotting(CtrlComponents *ctrlComp)
             :FSMState(ctrlComp, FSMStateName::TROTTING, "trotting"), 
              _est(ctrlComp->estimator), _phase(ctrlComp->phase), 
              _contact(ctrlComp->contact), _robModel(ctrlComp->robotModel), 
              _balCtrl(ctrlComp->balCtrl){
    _gait = new GaitGenerator(ctrlComp);

    const char *diagnosticPath = std::getenv("GO1_DIAGNOSTIC_CSV");
    const char *gait = std::getenv("GO1_GAIT");
    if (diagnosticPath && diagnosticPath[0] && !(gait && std::string(gait) == "canter")) {
        _diagnosticPath = diagnosticPath;
        // Allocate and touch the buffer before control starts. Write after shutdown.
        _diagnosticRows.resize(60000);
        _diagnosticStart = getSystemTime();
        std::cout << "Trot diagnostics enabled: first 60000 trot samples, saved on Ctrl+C to "
                  << _diagnosticPath << std::endl;
    }

    _gaitHeight = 0.08;

#ifdef ROBOT_TYPE_Go1
    _Kpp = Vec3(70, 70, 70).asDiagonal();
    _Kdp = Vec3(10, 10, 10).asDiagonal();
    _kpw = 780; 
    _Kdw = Vec3(70, 70, 70).asDiagonal();
    _KpSwing = Vec3(400, 400, 400).asDiagonal();
    _KdSwing = Vec3(10, 10, 10).asDiagonal();
#endif

#ifdef ROBOT_TYPE_A1
    _Kpp = Vec3(20, 20, 100).asDiagonal();
    _Kdp = Vec3(20, 20, 20).asDiagonal();
    _kpw = 400;
    _Kdw = Vec3(50, 50, 50).asDiagonal();
    _KpSwing = Vec3(400, 400, 400).asDiagonal();
    _KdSwing = Vec3(10, 10, 10).asDiagonal();
#endif

    _vxLim = _robModel->getRobVelLimitX();
    _vyLim = _robModel->getRobVelLimitY();
    _wyawLim = _robModel->getRobVelLimitYaw();

    const char *gaitSetting = std::getenv("GO1_GAIT");
    if (gaitSetting && std::string(gaitSetting) == "walk") {
        _vxLim << -0.10, 0.10;
        _vyLim << -0.10, 0.10;
        _gaitHeight = 0.04;
    }

}

State_Trotting::~State_Trotting(){
    if (!_diagnosticPath.empty()) {
        std::ofstream output(_diagnosticPath);
        output << "elapsed_s,trot_segment,sample_interval_ms,lx_deadzone,ly_deadzone,rx_deadzone,"
                  "vx_request_body,vy_request_body,yaw_rate_command,yaw_target,yaw_measured,gyro_z_global,"
                  "px_est_world,py_est_world,pz_est_world,px_target_world,py_target_world,pz_target_world,"
                  "vx_est_world,vy_est_world,vz_est_world,vx_command_world,vy_command_world,vz_command_world,"
                  "px_error_world,py_error_world,pz_error_world,vx_error_world,vy_error_world,vz_error_world,"
                  "contact_FR,contact_FL,contact_RR,contact_RL,phase_FR,phase_FL,phase_RR,phase_RL\n";
        output << std::setprecision(12);
        for (size_t row = 0; row < _diagnosticCount; ++row) {
            for (size_t column = 0; column < _diagnosticRows[row].size(); ++column) {
                if (column) output << ',';
                output << _diagnosticRows[row][column];
            }
            output << '\n';
        }
        output.close();
        if (output.fail()) {
            std::cerr << "Failed to save trot diagnostics to " << _diagnosticPath << std::endl;
        } else {
            std::cout << "Saved " << _diagnosticCount << " trot diagnostic samples to "
                      << _diagnosticPath << std::endl;
            if (_diagnosticCount == _diagnosticRows.size()) {
                std::cout << "Diagnostic buffer filled; later samples were omitted." << std::endl;
            }
        }
    }

    delete _gait;
}

void State_Trotting::enter(){
    _diagnosticPrevious = 0;
    ++_diagnosticSegment;
    _pcd = _est->getPosition();
    _pcd(2) = -_robModel->getFeetPosIdeal()(2, 0);
    _vCmdBody.setZero();
    _previousVelocityCommand.setZero();
    _stepping = false;
    _settledTime = 0.0;
    _yawCmd = _lowState->getYaw();
    _dYawCmdPast = 0.0;
    _Rd = rotz(_yawCmd);
    _wCmdGlobal.setZero();

    _ctrlComp->ioInter->zeroCmdPanel();
    _gait->restart();
}

void State_Trotting::exit(){
    _ctrlComp->ioInter->zeroCmdPanel();
    _ctrlComp->setAllSwing();
}

FSMStateName State_Trotting::checkChange(){
    if(_lowState->userCmd == UserCommand::L2_B){
        return FSMStateName::PASSIVE;
    }
    else if(_lowState->userCmd == UserCommand::L2_A){
        return FSMStateName::FIXEDSTAND;
    }
    else{
        return FSMStateName::TROTTING;
    }
}

void State_Trotting::run(){
    _posBody = _est->getPosition();
    _velBody = _est->getVelocity();
    _posFeet2BGlobal = _est->getPosFeet2BGlobal();
    _posFeetGlobal = _est->getFeetPos();
    _velFeetGlobal = _est->getFeetVel();
    _B2G_RotMat = _lowState->getRotMat();
    _G2B_RotMat = _B2G_RotMat.transpose();
    _yaw = _lowState->getYaw();
    _dYaw = _lowState->getDYaw();

    _userValue = _lowState->userValue;

    getUserCmd();
    calcCmd();

    _gait->setGait(_vCmdGlobal.segment(0,2), _wCmdGlobal(2), _gaitHeight);
    _gait->run(_posFeetGlobalGoal, _velFeetGlobalGoal);

    calcTau();
    calcQQd();

    if(checkStepOrNot()){
        _ctrlComp->setStartWave();
    }else{
        _ctrlComp->setAllStance();
    }

    _lowCmd->setTau(_tau);
    _lowCmd->setQ(vec34ToVec12(_qGoal));
    _lowCmd->setQd(vec34ToVec12(_qdGoal));

    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            _lowCmd->setSwingGain(i);
        }else{
            _lowCmd->setStableGain(i);
        }
    }

    recordDiagnostic();
}

void State_Trotting::recordDiagnostic(){
    if (_diagnosticCount >= _diagnosticRows.size()) return;
    const long long now = getSystemTime();
    const double interval = _diagnosticPrevious ? (now - _diagnosticPrevious) * 0.001 : 0.0;
    _diagnosticPrevious = now;
    _diagnosticRows[_diagnosticCount++] = {{
        (now - _diagnosticStart) * 0.000001, static_cast<double>(_diagnosticSegment), interval,
        _userValue.lx, _userValue.ly, _userValue.rx,
        _vCmdBody(0), _vCmdBody(1), _dYawCmd, _yawCmd, _yaw, _lowState->getGyroGlobal()(2),
        _posBody(0), _posBody(1), _posBody(2), _pcd(0), _pcd(1), _pcd(2),
        _velBody(0), _velBody(1), _velBody(2), _vCmdGlobal(0), _vCmdGlobal(1), _vCmdGlobal(2),
        _posError(0), _posError(1), _posError(2), _velError(0), _velError(1), _velError(2),
        double((*_contact)(0)), double((*_contact)(1)), double((*_contact)(2)), double((*_contact)(3)),
        (*_phase)(0), (*_phase)(1), (*_phase)(2), (*_phase)(3)
    }};
}

bool State_Trotting::checkStepOrNot(){
    if( (fabs(_vCmdBody(0)) > 0.03) ||
        (fabs(_vCmdBody(1)) > 0.03) ||
        (fabs(_posError(0)) > 0.08) ||
        (fabs(_posError(1)) > 0.08) ||
        (fabs(_vCmdGlobal(0)) > 0.03) ||
        (fabs(_vCmdGlobal(1)) > 0.03) ||
        (fabs(_velError(0)) > 0.05) ||
        (fabs(_velError(1)) > 0.05) ||
        (fabs(_dYawCmd) > 0.20) ){
        _stepping = true;
        _settledTime = 0.0;
        return _stepping;
    }

    // Require sustained low motion; one quiet sample must not end stepping.
    const bool settled = _velBody.head<2>().norm() < 0.03 &&
                         _velError.head<2>().norm() < 0.03 &&
                         _vCmdGlobal.head<2>().norm() < 0.01 &&
                         fabs(_lowState->getGyroGlobal()(2)) < 0.10;
    _settledTime = settled ? _settledTime + _ctrlComp->dt : 0.0;
    if (_settledTime >= 0.20) {
        _stepping = false;
        _settledTime = 0.20;
    }
    return _stepping;
}

void State_Trotting::setHighCmd(double vx, double vy, double wz){
    _vCmdBody(0) = vx;
    _vCmdBody(1) = vy;
    _vCmdBody(2) = 0; 
    _dYawCmd = wz;
}

void State_Trotting::getUserCmd(){
    /* Movement */
    _vCmdBody(0) =  invNormalize(_userValue.ly, _vxLim(0), _vxLim(1));
    _vCmdBody(1) = -invNormalize(_userValue.lx, _vyLim(0), _vyLim(1));
    _vCmdBody(2) = 0;

    /* Turning */
    _dYawCmd = -invNormalize(_userValue.rx, _wyawLim(0), _wyawLim(1));
    _dYawCmd = 0.9*_dYawCmdPast + (1-0.9) * _dYawCmd;
    _dYawCmdPast = _dYawCmd;
}

void State_Trotting::calcCmd(){
    /* Movement */
    _vCmdGlobal = _B2G_RotMat * _vCmdBody;

    // Limit each horizontal command axis to 0.5 m/s^2, including on release.
    const double velocityStep = 0.5 * _ctrlComp->dt;
    _vCmdGlobal(0) = saturation(_vCmdGlobal(0), Vec2(_previousVelocityCommand(0)-velocityStep,
                                                 _previousVelocityCommand(0)+velocityStep));
    _vCmdGlobal(1) = saturation(_vCmdGlobal(1), Vec2(_previousVelocityCommand(1)-velocityStep,
                                                 _previousVelocityCommand(1)+velocityStep));
    _previousVelocityCommand = _vCmdGlobal.head<2>();

    _pcd(0) = saturation(_pcd(0) + _vCmdGlobal(0) * _ctrlComp->dt, Vec2(_posBody(0) - 0.05, _posBody(0) + 0.05));
    _pcd(1) = saturation(_pcd(1) + _vCmdGlobal(1) * _ctrlComp->dt, Vec2(_posBody(1) - 0.05, _posBody(1) + 0.05));

    _vCmdGlobal(2) = 0;

    /* Turning */
    _yawCmd = _yawCmd + _dYawCmd * _ctrlComp->dt;

    _Rd = rotz(_yawCmd);
    _wCmdGlobal(2) = _dYawCmd;
}

void State_Trotting::calcTau(){
    _posError = _pcd - _posBody;
    _velError = _vCmdGlobal - _velBody;

    _ddPcd = _Kpp * _posError + _Kdp * _velError;
    _dWbd  = _kpw*rotMatToExp(_Rd*_G2B_RotMat) + _Kdw * (_wCmdGlobal - _lowState->getGyroGlobal());

    _ddPcd(0) = saturation(_ddPcd(0), Vec2(-3, 3));
    _ddPcd(1) = saturation(_ddPcd(1), Vec2(-3, 3));
    _ddPcd(2) = saturation(_ddPcd(2), Vec2(-5, 5));

    _dWbd(0) = saturation(_dWbd(0), Vec2(-40, 40));
    _dWbd(1) = saturation(_dWbd(1), Vec2(-40, 40));
    _dWbd(2) = saturation(_dWbd(2), Vec2(-10, 10));

    _forceFeetGlobal = - _balCtrl->calF(_ddPcd, _dWbd, _B2G_RotMat, _posFeet2BGlobal, *_contact);

    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            _forceFeetGlobal.col(i) = _KpSwing*(_posFeetGlobalGoal.col(i) - _posFeetGlobal.col(i)) + _KdSwing*(_velFeetGlobalGoal.col(i)-_velFeetGlobal.col(i));
        }
    }

    _forceFeetBody = _G2B_RotMat * _forceFeetGlobal;
    _q = vec34ToVec12(_lowState->getQ());
    _tau = _robModel->getTau(_q, _forceFeetBody);
}

void State_Trotting::calcQQd(){

    Vec34 _posFeet2B;
    _posFeet2B = _robModel->getFeet2BPositions(*_lowState,FrameType::BODY);
    
    for(int i(0); i<4; ++i){
        _posFeet2BGoal.col(i) = _G2B_RotMat * (_posFeetGlobalGoal.col(i) - _posBody);
        _velFeet2BGoal.col(i) = _G2B_RotMat * (_velFeetGlobalGoal.col(i) - _velBody); 
        // _velFeet2BGoal.col(i) = _G2B_RotMat * (_velFeetGlobalGoal.col(i) - _velBody - _B2G_RotMat * (skew(_lowState->getGyro()) * _posFeet2B.col(i)) );  //  c.f formula (6.12) 
    }
    
    _qGoal = vec12ToVec34(_robModel->getQ(_posFeet2BGoal, FrameType::BODY));
    _qdGoal = vec12ToVec34(_robModel->getQd(_posFeet2B, _velFeet2BGoal, FrameType::BODY));
}

