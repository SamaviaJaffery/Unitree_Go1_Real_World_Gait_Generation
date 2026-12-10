#ifndef CANTER_SUPPORT_TRANSFER_H
#define CANTER_SUPPORT_TRANSFER_H

#include <algorithm>
#include <array>
#include <cstdint>

class CanterSupportTransfer {
public:
    using FootForces = std::array<int16_t, 4>;
    enum class State { Inactive, Landing, Waiting, Unloading, Restoring, Holding,
                       FrontLeftReady, FrontLeftSwing, FrontLeftLanding, FrontLeftTimedOut };

    void begin(uint32_t tick) {
        _retriedUnloading = false;
        _lastTick = tick;
        transition(State::Landing);
    }

    void advance(double dt, bool rearRightAtTouchdown, const FootForces &force,
                 bool fresh, uint32_t tick, bool stable,
                 bool frontLeftFeasible, double swingDuration) {
        const bool newSample = fresh && tick != _lastTick;
        if (newSample) _lastTick = tick;
        const bool receivingLoaded = force[1] >= 75 && force[2] >= 75;
        _elapsed += dt;
        switch (_state) {
        case State::Inactive:
        case State::Holding:
            break;
        case State::Landing:
            if (newSample && qualify(rearRightAtTouchdown && receivingLoaded))
                transition(State::Waiting);
            break;
        case State::Waiting:
            if (_elapsed >= .40) {
                transition(State::Holding);
            } else if (newSample && qualify(receivingLoaded && stable, _retriedUnloading ? 15 : 3)) {
                _initialLoad = force;
                transition(State::Unloading);
            }
            break;
        case State::Unloading:
            if (!stable || (newSample && !receivingLoaded) || _elapsed >= .22) {
                transition(State::Restoring);
                break;
            }
            if (!newSample) break;
            _progress = std::min(1., _progress + dt / .080);
            if (_progress >= 1. && qualify(released(force, 0, 73) && released(force, 3, 88))) {
                _succeeded = true;
                transition(State::Restoring);
            }
            break;
        case State::Restoring:
            _progress = std::max(0., _progress - dt / .080);
            if (_progress <= 0.) {
                if (_succeeded) {
                    transition(State::FrontLeftReady);
                } else if (!_retriedUnloading) {
                    // With all support restored, requalify the receiving feet once.
                    _retriedUnloading = true;
                    transition(State::Waiting);
                } else {
                    transition(State::Holding);
                }
            }
            break;
        case State::FrontLeftReady:
            if (_elapsed >= .40) {
                transition(State::Holding);
            } else if (newSample && qualify(stable && frontLeftFeasible &&
                                            force[0] >= 100 && force[2] >= 100 && force[3] >= 100)) {
                transition(State::FrontLeftSwing);
            }
            break;
        case State::FrontLeftSwing:
            if (_elapsed >= swingDuration) transition(State::FrontLeftLanding);
            break;
        case State::FrontLeftLanding:
            if (newSample && qualify(force[1] >= 100)) {
                _cycleComplete = true;
                transition(State::Holding);
            } else if (_elapsed >= .06) {
                transition(State::FrontLeftTimedOut);
            }
            break;
        case State::FrontLeftTimedOut:
            break;
        }
    }

    State state() const { return _state; }
    bool active() const { return _state != State::Inactive; }
    bool rearRightLanded() const { return active() && _state != State::Landing; }
    bool frontLeftSwinging() const {
        return _state == State::FrontLeftSwing || _state == State::FrontLeftLanding;
    }
    double frontLeftPhase(double swingDuration) const {
        return _state == State::FrontLeftLanding ? 1. : _elapsed / swingDuration;
    }
    bool succeeded() const { return _succeeded; }
    bool cycleComplete() const { return _cycleComplete; }
    double unloadFraction() const { return _progress * _progress * (3. - 2. * _progress); }
    double unloadRate() const {
        const double rate = _state == State::Unloading ? 1. / .080 :
                            _state == State::Restoring ? -1. / .080 : 0.;
        return 6. * _progress * (1. - _progress) * rate;
    }

private:
    void transition(State state) {
        _state = state;
        _elapsed = 0.;
        _samples = 0;
    }

    bool qualify(bool condition, int requiredSamples = 3) {
        _samples = condition ? _samples + 1 : 0;
        return _samples >= requiredSamples;
    }

    bool released(const FootForces &force, int leg, int air) const {
        return force[leg] - air <= std::max(20, (_initialLoad[leg] - air) / 2);
    }

    State _state = State::Inactive;
    FootForces _initialLoad{};
    uint32_t _lastTick = 0;
    int _samples = 0;
    double _elapsed = 0., _progress = 0.;
    bool _succeeded = false;
    bool _retriedUnloading = false;
    bool _cycleComplete = false;
};

#endif
