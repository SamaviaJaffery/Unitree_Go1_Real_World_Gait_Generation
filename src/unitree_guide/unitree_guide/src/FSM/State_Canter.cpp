/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
 Experimental canter controller extensions.
***********************************************************************/
#include "FSM/State_Canter.h"
// QuadProg++ is included transitively by CtrlComponents.
#ifdef solve
#undef solve
#endif
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>

namespace {
constexpr double jointSpeedLimit = 14.;
constexpr double startupPreLift = .006;
double clip(double x, double lo, double hi) { return std::max(lo, std::min(hi, x)); }
Vec3 hip(int i) { return Vec3(i < 2 ? .1881 : -.1881, i % 2 ? .04675 : -.04675, 0); }
Vec3 limits() { return Vec3(23.7, 23.7, 35.55); }
} // namespace

State_Canter::State_Canter(CtrlComponents *c)
    : FSMState(c, FSMStateName::CANTER, "canter"),
      _period(c->ctrlPlatform == CtrlPlatform::REALROBOT ? .47 : .24),
      _gaitWave(_period, _duty, _bias), _gait(c, &_gaitWave) {
    const char *gait = std::getenv("GO1_GAIT");
    const char *path = std::getenv("GO1_DIAGNOSTIC_CSV");
    const char *trial = std::getenv("GO1_CANTER_TRIAL");
    _trial80mm = hardware() && trial && std::string(trial) == "--80mm";
    if (_trial80mm) std::cout << "Canter first swing clearance trial: 80 mm" << std::endl;
    if (gait && std::string(gait) == "canter" && path && path[0]) {
        _diagnosticPath = path;
        _diagnosticRows.resize(60000);
        _diagnosticStart = getSystemTime();
    }
}

State_Canter::~State_Canter() {
    if (_diagnosticPath.empty()) return;
    std::ofstream output(_diagnosticPath);
    output << "elapsed_s,segment,sample_interval_ms,stage,fault,lx_deadzone,ly_deadzone,rx_deadzone,"
              "vx_command_world,vy_command_world,com_x,com_y,com_z,com_vx,com_vy,com_vz,"
              "reference_x,reference_y,reference_z,yaw,gyro_z,roll,pitch,"
              "contact_FR,contact_FL,contact_RR,contact_RL,phase_FR,phase_FL,phase_RR,phase_RL";
    for (const char *prefix : {"tau_command_", "q_measured_", "dq_measured_", "tau_estimated_"}) {
        for (int i = 0; i < 12; ++i) output << ',' << prefix << i;
    }
    for (const char *prefix : {"foot_force_raw_", "foot_force_estimated_raw_", "support_force_z_command_"}) {
        for (const char *leg : {"FR", "FL", "RR", "RL"}) output << ',' << prefix << leg;
    }
    output << ",go1_feedback_tick,go1_feedback_fresh,startup_handoff_state,torque_blend,startup_unload_fraction"
           << ",foot_y_target_world_FR,foot_z_target_world_FR,foot_y_estimated_world_FR,foot_z_estimated_world_FR";
    for (const char *prefix : {"dq_raw_target_", "dq_command_", "kd_command_"}) {
        for (int i = 0; i < 12; ++i) output << ',' << prefix << i;
    }
    output << ",holding_last_support,support_transfer_state,support_transfer_fraction,"
              "front_left_support_feasible,support_transfer_succeeded,body_angular_speed,support_transfer_body_stable"
              ",requested_lateral_force_n,allocated_lateral_force_n,requested_roll_moment_nm,allocated_roll_moment_nm";
    for (const char *leg : {"FL", "RR"}) {
        for (const char *target : {"planned", "ik_input", "ik_output"}) {
            for (char axis : {'x', 'y', 'z'})
                output << ",foot_" << target << "_heading_" << axis << '_' << leg;
        }
    }
    output << ",requested_forward_force_n,allocated_forward_force_n,requested_pitch_moment_nm,allocated_pitch_moment_nm";
    for (const char *leg : {"FR", "FL", "RR", "RL"})
        output << ",allocated_forward_force_n_" << leg;
    output << '\n' << std::setprecision(12);
    for (size_t row = 0; row < _diagnosticCount; ++row) {
        for (size_t column = 0; column < _diagnosticRows[row].size(); ++column) {
            if (column) output << ',';
            output << _diagnosticRows[row][column];
        }
        output << '\n';
    }
    output.close();
    if (output.fail()) {
        std::cerr << "Failed to save canter diagnostics to " << _diagnosticPath << std::endl;
    } else {
        std::cout << "Saved " << _diagnosticCount << " canter samples to " << _diagnosticPath << std::endl;
    }
}

void State_Canter::enter() {
    _fault = _requested = false;
    _supportTransfer = CanterSupportTransfer{};
    _frontLeftSupportFeasible = false;
    _transferBodyStable = false;
    _transferRearTargetHeld = false;
    ++_diagnosticSegment;
    _diagnosticPrevious = 0;
    _stage = Stage::Waiting;
    _torqueBlend = _settledTime = 0;
    _standCommand = *_lowCmd;
    _tau.setZero();
    _qGoal.setZero();
    _qdGoal.setZero();
    _rawQdGoal.setZero();
    _optimizer.reset();
    _command.setZero();
    _position = _ctrlComp->estimator->getPosition();
    _velocity = _ctrlComp->estimator->getVelocity();
    _R0 = rotz(_lowState->getYaw());
    _R = _lowState->getRotMat();
    // Canter-only rigid model from the existing Unitree robot parameters.
    _mass = _ctrlComp->robotModel->getRobMass();
    _comBody = _ctrlComp->robotModel->getPcb();
    _comBody(0) = -0.005;  // Hardware canter trial: 5 mm behind the body origin.
    _inertia = _ctrlComp->robotModel->getRobInertial();
    updateComState();
    _reference = _comPosition;
    _hardwareCycleRepeated = false;
    _startingLateralPosition = _R0.col(1).dot(_comPosition);
    if (hardware()) {
        const Vec3 rpy = rotMatToRPY(_R);
        if (!rpy.allFinite() || !_comPosition.allFinite() || !_comVelocity.allFinite() ||
            _position(2) < .20 || _position(2) > .40 ||
            rpy.head<2>().cwiseAbs().maxCoeff() > .175 || _comVelocity.norm() > .10) {
            fail("Go1 must be upright and still before canter");
            return;
        }
    }
    _feet = _ctrlComp->estimator->getFeetPos();
    _feetVel.setZero();
    _gait.restart();
    _lastTick = getSystemTime();
    _phaseTime = 0;
    _ctrlComp->ioInter->zeroCmdPanel();
    _ctrlComp->setAllStance();
}

void State_Canter::exit() {
#ifdef COMPILE_WITH_SIMULATION
    _ctrlComp->estimator->setSimulationDt(_ctrlComp->dt);
#endif
    _ctrlComp->ioInter->zeroCmdPanel();
    _ctrlComp->setAllSwing();
}

FSMStateName State_Canter::checkChange() {
    if (_fault || _lowState->userCmd == UserCommand::L2_B)
        return FSMStateName::PASSIVE;
    if (_lowState->userCmd == UserCommand::L2_A) {
        // Hand back to fixed stand near the four-foot support window, not flight.
        double phase = std::fmod(_phaseTime, _period) / _period;
        if (!active() || (_supportTransfer.active()
                             ? _supportTransfer.state() == CanterSupportTransfer::State::Holding
                             : (_ctrlComp->contact->sum() == 4 && phase > .45)))
            return FSMStateName::FIXEDSTAND;
    }
    return FSMStateName::CANTER;
}

void State_Canter::updateCanterWave() {
    if (_fault) return;
    const long long now = getSystemTime();
    if (now < _lastTick) {
        fail("simulation clock reset; restart controller");
        return;
    }
    const double interval = (now - _lastTick) * 1e-6;
    if (hardware() && interval > .02) {
        fail("control gap exceeds 20 ms");
        return;
    }
    _dt = clip(interval, .0002, .02);
    _lastTick = now;
#ifdef COMPILE_WITH_SIMULATION
    _ctrlComp->estimator->setSimulationDt(_dt);
#endif
    if (_requested && _stage == Stage::Waiting) {
        _stageEpoch = now;
        _stage = Stage::Settling;
    }
    _ctrlComp->contact->setOnes();
    _ctrlComp->phase->setConstant(.5);
    if (_stage == Stage::Waiting)
        return;
    if (_stage == Stage::Settling) {
        const double settlingTime = (now - _stageEpoch) * 1e-6;
        if (hardware()) {
            const double u = clip(settlingTime, 0, 1);
            _torqueBlend = u*u*(3 - 2*u);
            if (settlingTime >= 2.5) {
                fail("Go1 did not settle during stand-to-torque transition");
                return;
            }
            if (_torqueBlend < 1 || _settledTime < .10) return;
        } else if (settlingTime < .4) {
            return;
        }
        if (hardware() && !_lowState->go1FeedbackAvailable) {
            fail("Go1 foot-force feedback unavailable at canter startup");
            return;
        }
        _stage = Stage::Running;
        _stageEpoch = now;
        if (!hardware()) _reference(2) = _height + (_R * _comBody)(2);
        if (hardware()) beginHardwareCycle();
    } else if (hardware()) {
        if (readyForNextHardwareCycle()) {
            _hardwareCycleRepeated = true;
            _command.setZero();
            _gait.restart();
            beginHardwareCycle();
        }
        const auto previous = _startupSupport.state();
        _startupSupport.advance(interval, _lowState->go1FootForce,
                                _lowState->go1FeedbackFresh, _lowState->go1FeedbackTick);
        if (previous != CanterStartupSupport::State::Unloading &&
            _startupSupport.state() == CanterStartupSupport::State::Unloading) {
            _unloadStartForceZ = _allocatedSupportForceZ.cwiseMax(5);
            _unloadStartFeet = _ctrlComp->estimator->getFeetPos();
        }
        if (previous == CanterStartupSupport::State::AwaitingLoad &&
            _startupSupport.state() == CanterStartupSupport::State::Confirmed) {
            _rearRightForceAtTouchdown = clip(_allocatedSupportForceZ(2), 5, 180);
        }
    }
    // Left lead: RR at 0, FR+RL at 0.15T, FL at 0.30T; flight at 0.82T..T.
    // u is elapsed time since this leg's touchdown; phase is local to stance/swing.
    _phaseTime = hardware() ? _startupSupport.phase() : (now - _stageEpoch) * 1e-6;
    // Sample on the touchdown side of exact phase boundaries despite roundoff.
    const double sampleTime = _phaseTime + (hardware() ? 1e-9 : 0);
    WaveGenerator::sampleContactPhase(sampleTime, _period, _duty, _bias,
                                      *_ctrlComp->phase, *_ctrlComp->contact, !hardware());
    if (hardware()) {
        const auto handoff = _startupSupport.state();
        const bool timedOut = handoff == CanterStartupSupport::State::TimedOut;
        const bool unloadTimedOut = handoff == CanterStartupSupport::State::UnloadTimedOut;
        if (_startupSupport.retainingRightRear()) {
            (*_ctrlComp->contact)(2) = 1;
            (*_ctrlComp->phase)(2) = .5;
        }
        // Keep the front left planted until it rejoins at its next nominal touchdown.
        if (_phaseTime < (1 + _lead) * _period) {
            (*_ctrlComp->contact)(1) = 1;
            (*_ctrlComp->phase)(1) = .5;
        }
        if (handoff == CanterStartupSupport::State::Unloading || unloadTimedOut) {
            for (int leg : {0, 3}) {
                (*_ctrlComp->contact)(leg) = 1;
                (*_ctrlComp->phase)(leg) = .5;
            }
        }
        if (handoff == CanterStartupSupport::State::AwaitingLoad || timedOut) {
            for (int leg : {0, 3}) {
                (*_ctrlComp->contact)(leg) = 0;
                (*_ctrlComp->phase)(leg) = 1;
            }
        }
        if (timedOut) fail("canter startup touchdown load not confirmed");
        if (unloadTimedOut) fail("canter startup liftoff load did not clear");
        if (_fault) return;

        updateSupportTransfer();
    }
}

void State_Canter::beginHardwareCycle() {
    // On repeats, shorten the planted interval before diagonal unloading by 24 ms.
    _supportTransfer = CanterSupportTransfer{};
    _frontLeftSupportFeasible = false;
    _transferBodyStable = false;
    _transferRearTargetHeld = false;
    const double startPhase = _lead * _period + (_hardwareCycleRepeated ? .024 : 0.);
    _startupSupport.begin(startPhase, (_bias(0) + _duty) * _period,
                          (1 + _bias(0)) * _period, _lowState->go1FootForce,
                          _lowState->go1FeedbackTick);
}

bool State_Canter::readyForNextHardwareCycle() {
    if (!_supportTransfer.cycleComplete()) return false;
    const auto &stick = _lowState->userValue;
    const auto &load = _lowState->go1FootForce;
    return _lowState->userCmd != UserCommand::L2_A &&
           _lowState->userCmd != UserCommand::L2_B &&
           std::hypot(.4 * stick.ly, .3 * stick.lx) > .03 &&
           _lowState->go1FeedbackAvailable && _lowState->go1FeedbackFresh &&
           load[0] > 93 && load[1] > 108 && load[2] > 108 && load[3] > 108 &&
           _transferBodyStable && _comVelocity.norm() <= .10;
}

void State_Canter::updateSupportTransfer() {
    using TransferState = CanterSupportTransfer::State;
    const auto tick = _lowState->go1FeedbackTick;
    if (!_supportTransfer.active()) {
        if (_startupSupport.state() != CanterStartupSupport::State::Confirmed ||
            _phaseTime < (1 + _bias(0) + _duty) * _period)
            return;
        _supportTransfer.begin(tick);
    }

    const bool atRearRightTouchdown = _phaseTime >= 2 * _period;
    const bool wasLanded = _supportTransfer.rearRightLanded();
    const auto previous = _supportTransfer.state();
    _transferBodyStable = std::abs(_comPosition(2) - _reference(2)) <= .03 &&
                          std::abs(_comVelocity(2)) <= .15 &&
                          _lowState->getGyro().norm() <= 2;
    _supportTransfer.advance(_dt, atRearRightTouchdown, _lowState->go1FootForce,
                             _lowState->go1FeedbackFresh && _lowState->go1FeedbackAvailable,
                             tick, _transferBodyStable,
                             _frontLeftSupportFeasible, _gaitWave.getTswing());
    if (previous != TransferState::Unloading && _supportTransfer.state() == TransferState::Unloading) {
        _transferStartForceZ = _allocatedSupportForceZ.cwiseMax(5);
        _transferStartFeet = _ctrlComp->estimator->getFeetPos();
    }
    if (previous != TransferState::Holding && _supportTransfer.state() == TransferState::Holding)
        std::cout << (_supportTransfer.cycleComplete() ? "Canter supported cycle complete"
                                                       : "Canter load transfer held or aborted")
                  << std::endl;

    for (int leg : {0, 1, 3}) {
        (*_ctrlComp->contact)(leg) = 1;
        (*_ctrlComp->phase)(leg) = .5;
    }
    if (_supportTransfer.frontLeftSwinging()) {
        (*_ctrlComp->contact)(1) = 0;
        (*_ctrlComp->phase)(1) = _supportTransfer.frontLeftPhase(_gaitWave.getTswing());
    } else if (previous == TransferState::FrontLeftLanding) {
        (*_ctrlComp->phase)(1) = 0.;  // Anchor stance at the measured touchdown.
    }
    if (_supportTransfer.state() == TransferState::FrontLeftTimedOut)
        fail("canter front-left touchdown load not confirmed");

    if (_supportTransfer.rearRightLanded()) {
        (*_ctrlComp->contact)(2) = 1;
        (*_ctrlComp->phase)(2) = wasLanded ? .5 : 0.;
    } else if (atRearRightTouchdown) {
        (*_ctrlComp->contact)(2) = 0;
        (*_ctrlComp->phase)(2) = 1.;
    }
}

double State_Canter::startupUnloadBlend(int leg) const {
    if (_supportTransfer.active() && (leg == 0 || leg == 3))
        return _supportTransfer.unloadFraction();
    if (hardware() && active() && (leg == 0 || leg == 3) &&
        _startupSupport.state() == CanterStartupSupport::State::Unloading)
        return _startupSupport.unloadFraction();
    return 0.;
}

void State_Canter::footTrajectory() {
    const bool firstSwing = hardware() && active() && _startupSupport.retainingRightRear();
    _gait.setGait(_command.head<2>(), 0, _clearance);
    _gait.run(_feet, _feetVel, firstSwing || _supportTransfer.frontLeftSwinging());
    if (_supportTransfer.frontLeftSwinging() && !_hardwareCycleRepeated) {
        const Vec3 left = _R0.col(1);
        const double lateral = left.dot(_feet.col(1));
        if ((*_ctrlComp->phase)(1) == 0.) {
            // The planner anchors this first swing at measured liftoff.
            _frontLeftLiftoffLateral = lateral;
            _limitFrontLeftInward = _lowState->userValue.lx == 0.;
        }
        if (_limitFrontLeftInward) {
            _feet.col(1) += left * std::max(0., _frontLeftLiftoffLateral - lateral);
            _feetVel.col(1) -= left * std::min(0., left.dot(_feetVel.col(1)));
        }
    }
    if (_hardwareCycleRepeated && _supportTransfer.frontLeftSwinging()) {
        const double phase = (*_ctrlComp->phase)(1);
        if (phase == 0.) {
            const auto &stick = _lowState->userValue;
            _widenFrontLeftSwing = stick.ly > 0. && stick.lx == 0. && stick.rx == 0.;
        }
        if (_widenFrontLeftSwing) {
            // Shift the nominal touchdown left using the planner's horizontal swing profile.
            const Vec3 offset = .010 * _R0.col(1);
            const double angle = 2. * M_PI * phase;
            _feet.col(1) += offset * (phase - std::sin(angle) / (2. * M_PI));
            _feetVel.col(1) += offset * ((1. - std::cos(angle)) / _gaitWave.getTswing());
        }
    }
    if (_supportTransfer.active() && !_supportTransfer.rearRightLanded() &&
        _phaseTime >= 2 * _period) {
        if (!_transferRearTargetHeld) {
            _transferRearTarget = _feet.col(2);
            _transferRearTargetHeld = true;
        }
        _feet.col(2) = _transferRearTarget;
        _feetVel.col(2).setZero();
    }
    if (_supportTransfer.unloadFraction() > 0.) {
        for (int leg : {0, 3}) {
            _feet.col(leg) = _transferStartFeet.col(leg);
            _feet(2, leg) += startupPreLift * _supportTransfer.unloadFraction();
            _feetVel.col(leg).setZero();
            _feetVel(2, leg) = startupPreLift * _supportTransfer.unloadRate();
        }
    }
    if (!firstSwing) return;

    const bool unloading = _startupSupport.state() == CanterStartupSupport::State::Unloading;
    for (int leg : {0, 3}) {
        if (!unloading && (*_ctrlComp->contact)(leg)) continue;
        if (unloading) {
            _feet.col(leg) = _unloadStartFeet.col(leg);
            _feetVel.col(leg).setZero();
            _feet(2, leg) += startupPreLift * _startupSupport.unloadFraction();
            _feetVel(2, leg) = startupPreLift * _startupSupport.unloadRate();
        } else {
            // Keep the planned horizontal swing and continue the vertical pre-lift.
            const double phase = (*_ctrlComp->phase)(leg);
            const double angle = 2. * M_PI * phase;
            const double base = phase < .5 ? startupPreLift : 0.;
            const double travel = (_trial80mm ? .080 : _clearance) - base;
            _feet(2, leg) = _unloadStartFeet(2, leg) + base + travel * (1. - std::cos(angle)) * .5;
            _feetVel(2, leg) = travel * M_PI * std::sin(angle) / _gaitWave.getTswing();
        }
    }
}

Vec6 State_Canter::bodyWrench() {
    const double mass = _mass;
    const Vec3 gyro = _lowState->getGyroGlobal();
    const double stanceEnd = (_lead + _duty) * _period, flight = _period - stanceEnd;
    double z = active() || hardware() ? _reference(2) : _height + (_R * _comBody)(2);
    double vz = 0, az = 0;
    // Periodic vertical motion: constant upward acceleration in support,
    // ballistic acceleration -g in flight; z and dz match at both boundaries.
    if (active() && !_supportTransfer.active() && !(hardware() && _startupSupport.retainingRightRear())) {
        double t = std::fmod(_phaseTime, _period);
        double v0 = -9.81 * flight * .5,
               as = 9.81 * flight / stanceEnd;
        if (t < stanceEnd) {
            z += v0 * t + .5 * as * t * t; //second eq of motion
            vz = v0 + as * t;
            az = as;
        } else {
            double f = t - stanceEnd;
            z += -v0 * f - 0.5*9.81 * f * f;
            vz = -v0 - 9.81 * f;
            az = -9.81;
        }
        if (hardware()) {
            // Start at the held height with zero vertical velocity and acceleration.
            // Blend into the periodic reference over one cycle after confirmed touchdown.
            const double sinceTouchdown = _phaseTime - (1 + _bias(0)) * _period;
            const double u = clip(sinceTouchdown / _period, 0., 1.);
            const double blend = u * u * u * (10. + u * (-15. + 6. * u));
            const double blendRate = 30. * u * u * (1. - u) * (1. - u) / _period;
            const double blendAccel = 60. * u * (1. - u) * (1. - 2. * u) / (_period * _period);
            const double heightOffset = z - _reference(2);
            az = blend * az + 2. * blendRate * vz + blendAccel * heightOffset;
            vz = blend * vz + blendRate * heightOffset;
            z = _reference(2) + blend * heightOffset;
        }
    }
    // Hold position during settling; integrate the velocity command once active.
    const auto handoff = _startupSupport.state();
    const bool holdingPhase = _supportTransfer.active() ||
                             (hardware() && (handoff == CanterStartupSupport::State::Unloading ||
                                             handoff == CanterStartupSupport::State::AwaitingLoad));
    Vec3 desV = active() && !holdingPhase ? _command : Vec3::Zero();
    if (active())
        _reference.head<2>() += desV.head<2>() * _dt;
    Vec3 err = _reference - _comPosition;
    // Cartesian CoM PD: a*=a_ff + Kp*(p*-p) + Kd*(v*-v).
    Vec3 ddP;
    ddP(0) = (active() ? 20. : 100.) * err(0) +
             (active() ? 8. : 20.) * (desV(0) - _comVelocity(0));
    ddP(1) =
        (active() ? 50. : 100.) * err(1) + (active() ? 12. : 20.) * (desV(1) - _comVelocity(1));
    ddP(2) = az + 150 * (z - _comPosition(2)) + 20 * (vz - _comVelocity(2));
    const auto &contact = *_ctrlComp->contact;
    if (hardware() && active() && _hardwareCycleRepeated && _lowState->userValue.lx == 0. &&
        contact(0) && contact(1) && !contact(2) && contact(3)) {
        // The three receiving feet can correct sideways drift during right-rear swing.
        constexpr double maxCorrectionForce = 6.;
        constexpr double fullCorrectionDistance = .02;
        const Vec3 sideways = _R0.col(1);
        const double lateralError = _startingLateralPosition - sideways.dot(_comPosition);
        const double correction = clip(lateralError / fullCorrectionDistance, -1., 1.);
        const double phase = clip((*_ctrlComp->phase)(2), 0., 1.);
        const double ramp = std::sin(M_PI * phase);
        ddP += sideways * (maxCorrectionForce * correction * ramp * ramp / mass);

        constexpr double brakeTaperStart = .35;
        const auto &stick = _lowState->userValue;
        if (stick.ly > 0. && stick.rx == 0. && _supportTransfer.state() == CanterSupportTransfer::State::Landing &&
            phase > brakeTaperStart && phase < 1.) {
            // Ease only the backward component while the other three feet support forward travel.
            const Vec3 forward = _R0.col(0);
            const double u = (phase - brakeTaperStart) / (1. - brakeTaperStart);
            const double taper = std::sin(M_PI * u);
            ddP -= forward * (std::min(0., forward.dot(ddP)) * taper * taper);
        }
    }
    if (!ddP.allFinite()) {
        fail("body acceleration");
        return Vec6::Zero();
    }
    
    for (int i = 0; i < 2; ++i)
        ddP(i) = clip(ddP(i), -4, 4);
    ddP(2) = clip(ddP(2), -9.81, 15);
    
    // SO(3) attitude PD: rotation-vector error and measured angular damping.
    const Vec3 errorInHeading = _R0.transpose() * rotMatToExp(_R0 * _R.transpose());
    const Vec3 attitudeKp(100., 160., 100.);  // Roll, pitch, yaw in the starting heading frame.
    const Vec3 attitudeKd(12., 13., 12.);
    const Vec3 gyroInHeading = _R0.transpose() * gyro;
    Vec3 dW = _R0 * (attitudeKp.cwiseProduct(errorInHeading) - attitudeKd.cwiseProduct(gyroInHeading));
    
    if (!dW.allFinite()) {
        fail("angular acceleration");
        return Vec6::Zero();
    }
    
    for (int i = 0; i < 3; ++i)
        dW(i) = clip(dW(i), -60, 60);
    
        // Centroidal Newton-Euler wrench [m*(a*-g); I_world*alpha* + omega x I_world*omega].
    Vec6 requestedWrench;
    requestedWrench.head<3>() = mass * (ddP - Vec3(0, 0, -9.81));
    const Mat3 inertiaWorld = _R * _inertia * _R.transpose();
    requestedWrench.tail<3>() = inertiaWorld * dW + gyro.cross(inertiaWorld * gyro);
    
    return requestedWrench;
}

void State_Canter::allocateForces(const Vec6 &requestedWrench) {
    Vec34 feetFromCom = _ctrlComp->robotModel->getFeet2BPositions(*_lowState, FrameType::GLOBAL);
    std::array<Mat3, 4> forceToTorque;
    for (int i = 0; i < 4; ++i) {
        feetFromCom.col(i) -= _R * _comBody; // feet position relative to CoM
        forceToTorque[i] = _jacobians[i].transpose() * _R.transpose();
    }
    Vec6 weights;
    weights << 1, 1.4, 1, 100, 100, 80;
    Vec34 ground;
    VecInt4 supportContact = *_ctrlComp->contact;
    // Emphasize world-X force during the repeated FL/RR diagonal swing-support phase.
    if (hardware() && active() && _hardwareCycleRepeated &&
        supportContact == VecInt4(0, 1, 1, 0))
        weights(0) = 2.;
    Vec4 normalForceCaps = Vec4::Constant(180);
    Vec4 normalForceFloors = Vec4::Constant(5);
    if (hardware() && active() && _startupSupport.state() == CanterStartupSupport::State::Unloading) {
        const double remaining = 1. - _startupSupport.unloadFraction();
        for (int leg : {0, 3}) {
            normalForceFloors(leg) *= remaining;
            normalForceCaps(leg) = _unloadStartForceZ(leg) * remaining;
            if (remaining == 0.) supportContact(leg) = 0;
        }
    }
    if (hardware() && active() && _startupSupport.state() == CanterStartupSupport::State::Confirmed) {
        // Ease the rear-right support floor down over the first 60 ms after confirmation.
        const double sinceTouchdown = _phaseTime - (1 + _bias(0)) * _period;
        const double remaining = clip(1 - sinceTouchdown / .060, 0, 1);
        normalForceFloors(2) += remaining * (_rearRightForceAtTouchdown - 5);
    }
    const double unload = _supportTransfer.unloadFraction();
    if (unload > 0.) {
        for (int leg : {0, 3}) {
            normalForceFloors(leg) *= 1. - unload;
            normalForceCaps(leg) = (1. - unload) * _transferStartForceZ(leg);
            if (unload >= 1.) supportContact(leg) = 0;
        }
    }
    const Vec34 measuredFeet = _ctrlComp->estimator->getFeetPos();
    const Vec34 measuredVel = _ctrlComp->estimator->getFeetVel();
    Vec34 swingForce = Vec34::Zero();
    ContactForceOptimizer::TorqueBounds bounds;
    const Vec34 measuredQ = _lowState->getQ();
    for (int leg = 0; leg < 4; ++leg) {
        const double blend = (*_ctrlComp->contact)(leg) ? startupUnloadBlend(leg) : 1.;
        if (blend > 0.)
            swingForce.col(leg) = blend * (400 * (_feet.col(leg) - measuredFeet.col(leg)) +
                                           12 * (_feetVel.col(leg) - measuredVel.col(leg)));
        if (_supportTransfer.active()) {
            const double kd = .8 + .2 * blend;
            const double kp = .8 + (30. - .8) * blend;
            const Vec3 offset = forceToTorque[leg] * swingForce.col(leg) +
                                kp * (_qGoal.segment<3>(3 * leg) - measuredQ.col(leg)) +
                                kd * _qdGoal.segment<3>(3 * leg);
            const Vec3 headroom = limits().array() - kd * jointSpeedLimit;
            // The optimizer bounds the ground-force torque. Adding offset must fit within ±headroom.
            bounds.lower.col(leg) = -headroom - offset;
            bounds.upper.col(leg) = headroom - offset;
        }
    }
    if (!swingForce.allFinite()) {
        fail("non-finite swing force");
        return;
    }

    using TransferState = CanterSupportTransfer::State;
    if (_supportTransfer.state() == TransferState::FrontLeftReady) {
        const VecInt4 receiving(1, 0, 1, 1);
        ContactForceOptimizer check;
        Vec34 prediction;
        _frontLeftSupportFeasible = check.allocate(
            feetFromCom, receiving, forceToTorque, limits(), weights,
            requestedWrench, prediction, normalForceCaps, normalForceFloors, &bounds);
        if (_frontLeftSupportFeasible) {
            const Vec3 achievedForce = prediction.rowwise().sum();
            Vec3 achievedMoment = Vec3::Zero();
            for (int leg = 0; leg < 4; ++leg)
                achievedMoment += feetFromCom.col(leg).cross(prediction.col(leg));
            _frontLeftSupportFeasible =
                (achievedForce - requestedWrench.head<3>()).norm() <= .30* _mass * 9.81 &&
                (achievedMoment - requestedWrench.tail<3>()).norm() <= 2.4 &&
                std::abs(achievedMoment(0) - requestedWrench(3)) <= 1.2;
        }
    }
    const auto *torqueBounds = _supportTransfer.rearRightLanded() ? &bounds : nullptr;
    if (!_optimizer.allocate(feetFromCom, supportContact, forceToTorque, limits(), weights,
                             requestedWrench, ground, normalForceCaps, normalForceFloors,
                             torqueBounds)) {
        fail("force QP infeasible/non-finite");
        return;
    }
    _allocatedSupportForceZ = ground.row(2).transpose();
    _supportForceAllocated = true;
    if (!_diagnosticPath.empty() && active()) {
        _diagnosticRequestedWrench = requestedWrench;
        _diagnosticForwardForceByLeg = ground.transpose() * _R0.col(0);
        _diagnosticAllocatedWrench.head<3>() = ground.rowwise().sum();
        _diagnosticAllocatedWrench.tail<3>().setZero();
        for (int i = 0; i < 4; ++i)
            _diagnosticAllocatedWrench.tail<3>() += feetFromCom.col(i).cross(ground.col(i));
    }
    const Vec34 force = swingForce - ground;
    if (!force.allFinite()) {
        fail("non-finite foot force");
        return;
    }
    //tau_ff = J(q)^T * F_body; reuse the Unitree Jacobians.
    const Vec34 forceBody = _R.transpose() * force;
    for (int i = 0; i < 4; ++i)
        _tau.segment<3>(3 * i) = _jacobians[i].transpose() * forceBody.col(i);
}


void State_Canter::jointTargets() {
    Vec34 p, v;
    for (int i = 0; i < 4; ++i) {
        p.col(i) = _R.transpose() * (_feet.col(i) - _position);
        // Project to the reachable workspace before Unitree position IK.
        Vec3 h = p.col(i) - hip(i);
        double yz = h.tail<2>().norm();
        if (yz < .10) {
            if (yz < 1e-8)
                h(2) = -.10; //zero safeguard
            else
                h.tail<2>() *= .10 / yz; //scale outward if too close.
        }
        yz = h.tail<2>().norm();
        
        if (yz > .38) {
            h.tail<2>() *= .38 / yz; //scale inward
            yz = .38;
        }

        double maxX = std::sqrt(.385 * .385 - yz * yz);
        if (std::abs(h(0)) > maxX) {
            h(0) = clip(h(0), -maxX, maxX);
        }
        p.col(i) = hip(i) + h;
        v.col(i) =
            _R.transpose() * (_feetVel.col(i) - _velocity) - _lowState->getGyro().cross(p.col(i));
    }
    _qGoal = _ctrlComp->robotModel->getQ(p, FrameType::BODY); //p and v in body frame
    if (!_diagnosticPath.empty() && active()) _diagnosticIkInput = p;

    for (int i = 0; i < 4; ++i) {
        _jacobians[i] = _ctrlComp->robotModel->getJaco(*_lowState, i);
        const Mat3 &J = _jacobians[i];
        // Damped inverse velocity kinematics: J^T*(J*J^T+lambda^2*I)^(-1)*v.
        _qdGoal.segment<3>(3 * i) =
            J.transpose() * (J * J.transpose() + .0004 * Mat3::Identity()).ldlt().solve(v.col(i));
    }
    if (!_qGoal.allFinite() || !_qdGoal.allFinite()) {
        fail("inverse kinematics");
        return;
    }
    _rawQdGoal = _qdGoal;
    for (int i = 0; i < 12; ++i) {
        int j = i % 3;
        const double lower[] = {-.863, -.686, -2.818}, upper[] = {.863, 4.501, -.888};
        _qGoal(i) = clip(_qGoal(i), lower[j] + .01, upper[j] - .01);
        _qdGoal(i) = clip(_qdGoal(i), -jointSpeedLimit, jointSpeedLimit);
    }
}
// Control pipeline: estimate -> trajectory -> joint targets -> body wrench -> forces -> torque.
void State_Canter::run() {
    _supportForceAllocated = false;
    if (_fault) {
        fail("latched fault");
        return;
    }
    _position = _ctrlComp->estimator->getPosition();
    _velocity = _ctrlComp->estimator->getVelocity();
    _R = _lowState->getRotMat();
    if (!_position.allFinite() || !_velocity.allFinite() || !_R.allFinite() ||
        !_lowState->getQ().allFinite() || !_lowState->getQd().allFinite() ||
        !_lowState->getGyro().allFinite()) {
        fail("measured state");
        return;
    } //prevents NANs

    const bool hardware = this->hardware();
    if (hardware && _lowState->userCmd == UserCommand::L2_B) {
        fail("passive requested");
        return;
    }
    const double maxJointSpeed = _lowState->getQd().cwiseAbs().maxCoeff();
    if (maxJointSpeed > (hardware ? jointSpeedLimit : 80.)) {
        fail("measured overspeed");
        return;
    }

    updateComState();
    if (!_comPosition.allFinite() || !_comVelocity.allFinite() || !_inertia.allFinite()) {
        fail("mass properties");
        return;
    }
    
    if (hardware) {
        const Vec3 rpy = rotMatToRPY(_R);
        if (!rpy.allFinite() || rpy.head<2>().cwiseAbs().maxCoeff() > .262 ||
            std::abs(_comPosition(2) - _reference(2)) > .08 ||
            std::abs(_comVelocity(2)) > .60) {
            fail("hardware tilt, height or vertical speed limit");
            return;
        }
        if (_stage == Stage::Settling && _torqueBlend >= 1) {
            const bool settled = maxJointSpeed < 1 && _comVelocity.norm() < .10 &&
                                 rpy.head<2>().cwiseAbs().maxCoeff() < .175;
            _settledTime = settled ? _settledTime + _dt : 0;
        }
    }

    Vec3 targetCommand = _R0 * Vec3(invNormalize(_lowState->userValue.ly, -.4, .4),
                                          -invNormalize(_lowState->userValue.lx, -.3, .3), 0);
    if (hardware && targetCommand.norm() > .16) targetCommand *= .16 / targetCommand.norm();
    for (int i = 0; i < 2; ++i)
        _command(i) += clip(targetCommand(i) - _command(i), -.3 * _dt, .3 * _dt);
    _requested = _requested || targetCommand.head<2>().norm() > .03;
    if (hardware && _stage == Stage::Waiting) {
        recordDiagnostic();
        return;
    }
    footTrajectory();
    jointTargets();
    if (_fault)
        return;
    const Vec6 wrench = bodyWrench();
    if (_fault)
        return;
    allocateForces(wrench);
    if (_fault)
        return;
    if (!_tau.allFinite()) {
        fail("force/torque");
        return;
    }
    applyJointControl();
    if (!_fault) recordDiagnostic();
}

void State_Canter::recordDiagnostic() {
    if (_diagnosticCount >= _diagnosticRows.size()) return;
    const long long now = getSystemTime();
    const Vec3 rpy = rotMatToRPY(_R);
    auto &row = _diagnosticRows[_diagnosticCount++];
    row = {{(now - _diagnosticStart) * 1e-6, double(_diagnosticSegment),
            _diagnosticPrevious ? (now - _diagnosticPrevious) * .001 : 0,
            double(_stage), double(_fault), _lowState->userValue.lx, _lowState->userValue.ly,
            _lowState->userValue.rx, _command(0), _command(1),
            _comPosition(0), _comPosition(1), _comPosition(2),
            _comVelocity(0), _comVelocity(1), _comVelocity(2),
            _reference(0), _reference(1), _reference(2), rpy(2), _lowState->getGyroGlobal()(2), rpy(0), rpy(1),
            double((*_ctrlComp->contact)(0)), double((*_ctrlComp->contact)(1)),
            double((*_ctrlComp->contact)(2)), double((*_ctrlComp->contact)(3)),
            (*_ctrlComp->phase)(0), (*_ctrlComp->phase)(1), (*_ctrlComp->phase)(2), (*_ctrlComp->phase)(3)}};
    for (int i = 0; i < 12; ++i) {
        row[31 + i] = _lowCmd->motorCmd[i].tau;
        row[43 + i] = _lowState->motorState[i].q;
        row[55 + i] = _lowState->motorState[i].dq;
    }
    const double unavailable = std::numeric_limits<double>::quiet_NaN();
    const bool hasFeedback = _lowState->go1FeedbackAvailable;
    for (int i = 0; i < 12; ++i) {
        row[67 + i] = hasFeedback ? _lowState->motorState[i].tauEst : unavailable;
    }
    for (int i = 0; i < 4; ++i) {
        row[79 + i] = hasFeedback ? _lowState->go1FootForce[i] : unavailable;
        row[83 + i] = hasFeedback ? _lowState->go1FootForceEstimate[i] : unavailable;
        row[87 + i] = _supportForceAllocated && !_fault ? _allocatedSupportForceZ(i) : unavailable;
    }
    row[91] = hasFeedback ? _lowState->go1FeedbackTick : unavailable;
    row[92] = _lowState->go1FeedbackFresh;
    row[93] = hardware() && active() ? static_cast<double>(_startupSupport.state()) : unavailable;
    row[94] = hardware() && !_fault ? _torqueBlend : unavailable;
    row[95] = hardware() && active() ? _startupSupport.unloadFraction() : unavailable;
    const Vec3 frontRight = _ctrlComp->estimator->getFootPos(0);
    row[96] = active() && !_fault ? _feet(1, 0) : unavailable;
    row[97] = active() && !_fault ? _feet(2, 0) : unavailable;
    row[98] = frontRight(1);
    row[99] = frontRight(2);
    for (int i = 0; i < 12; ++i) {
        row[100 + i] = active() && !_fault ? _rawQdGoal(i) : unavailable;
        row[112 + i] = _lowCmd->motorCmd[i].dq;
        row[124 + i] = _lowCmd->motorCmd[i].Kd;
    }
    row[136] = 0;  // This test never enters the former single-foot hold.
    row[137] = static_cast<double>(_supportTransfer.state());
    row[138] = _supportTransfer.unloadFraction();
    row[139] = _supportTransfer.state() == CanterSupportTransfer::State::FrontLeftReady
                   ? double(_frontLeftSupportFeasible) : unavailable;
    row[140] = _supportTransfer.succeeded();
    row[141] = _lowState->getGyro().norm();
    row[142] = _transferBodyStable;
    std::fill(row.begin() + 143, row.end(), unavailable);
    if (active() && _supportForceAllocated && !_fault) {
        const Vec3 forward = _R0.col(0);
        const Vec3 sideways = _R0.col(1);
        row[143] = sideways.dot(_diagnosticRequestedWrench.head<3>());
        row[144] = sideways.dot(_diagnosticAllocatedWrench.head<3>());
        row[145] = forward.dot(_diagnosticRequestedWrench.tail<3>());
        row[146] = forward.dot(_diagnosticAllocatedWrench.tail<3>());

        LowlevelState targetState;
        targetState.setQ(_qGoal);
        size_t column = 147;
        for (int leg : {1, 2}) {
            const Vec3 planned = _feet.col(leg);
            const Vec3 ikInput = _position + _R * _diagnosticIkInput.col(leg);
            const Vec3 ikOutput = _position + _R *
                _ctrlComp->robotModel->getFootPosition(targetState, leg, FrameType::BODY);
            for (const Vec3 &target : {planned, ikInput, ikOutput}) {
                const Vec3 headingTarget = _R0.transpose() * target;
                for (int axis = 0; axis < 3; ++axis) row[column++] = headingTarget(axis);
            }
        }
        row[column++] = forward.dot(_diagnosticRequestedWrench.head<3>());
        row[column++] = forward.dot(_diagnosticAllocatedWrench.head<3>());
        row[column++] = sideways.dot(_diagnosticRequestedWrench.tail<3>());
        row[column++] = sideways.dot(_diagnosticAllocatedWrench.tail<3>());
        for (int leg = 0; leg < 4; ++leg)
            row[column++] = _diagnosticForwardForceByLeg(leg);
    }
    _diagnosticPrevious = now;
}
void State_Canter::applyJointControl() {
    const Vec12 q = vec34ToVec12(_lowState->getQ()), qd = vec34ToVec12(_lowState->getQd());
    const bool motorDamping = hardware() && active();
    Vec12 motorKd = Vec12::Zero();
    for (int i = 0; i < 12; ++i) {
        const int leg = i / 3;
        const double swingBlend = (*_ctrlComp->contact)(leg) ? startupUnloadBlend(leg) : 1.;
        const double kd = .8 + .2 * swingBlend;
        const double kp = .8 + (30. - .8) * swingBlend;
        const double effortLimit = limits()(i % 3);
        _tau(i) += kp * (_qGoal(i) - q(i));
        if (motorDamping) {
            motorKd(i) = kd;
            // Reserve effort for motor-side damping over the allowed speed range.
            const double headroom = effortLimit - kd * jointSpeedLimit;
            const double targetTorque = kd * _qdGoal(i);
            _tau(i) = clip(_tau(i), -headroom - targetTorque, headroom - targetTorque);
        } else {
            _tau(i) += kd * (_qdGoal(i) - qd(i));
            _tau(i) = clip(_tau(i), -effortLimit, effortLimit);
        }
    }
    if (!_tau.allFinite()) {
        fail("total torque");
        return;
    }
    for (int i = 0; i < 12; ++i) {
        auto &m = _lowCmd->motorCmd[i];
        m.mode = 10;
        m.q = _qGoal(i);
        m.dq = _qdGoal(i);
        m.tau = _tau(i);
        m.Kp = 0;
        m.Kd = motorKd(i);
        if (hardware() && !active()) {
            const auto &stand = _standCommand.motorCmd[i];
            m.q = stand.q;
            m.dq = stand.dq;
            m.tau = (1 - _torqueBlend) * stand.tau + _torqueBlend * m.tau;
            m.Kp = (1 - _torqueBlend) * stand.Kp;
            m.Kd = (1 - _torqueBlend) * stand.Kd;
        }
    }
}
void State_Canter::updateComState() {
    // A constant body-frame CoM rotates with the body; no articulated model is evaluated.
    _comPosition = _position + _R * _comBody;
    _comVelocity = _velocity + _lowState->getGyroGlobal().cross(_R * _comBody);
}

void State_Canter::fail(const char *stage) {
    const bool newFault = !_fault;
    if (newFault) std::cerr << "Canter failsafe: " << stage << std::endl;
    _fault = true;
    _ctrlComp->ioInter->setPassive();
    for (auto &m : _lowCmd->motorCmd) {
        m.mode = 10;
        m.q = 0;
        m.dq = 0;
        m.tau = 0;
        m.Kp = 0;
        m.Kd = _ctrlComp->ctrlPlatform == CtrlPlatform::REALROBOT ? 3 : 8;
    }
    if (newFault) recordDiagnostic();
}
