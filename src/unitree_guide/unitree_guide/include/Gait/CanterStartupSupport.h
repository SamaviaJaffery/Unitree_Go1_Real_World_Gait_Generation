#ifndef CANTER_STARTUP_SUPPORT_H
#define CANTER_STARTUP_SUPPORT_H

#include <algorithm>
#include <array>
#include <cstdint>

// Go1 foot-force readings have an unloaded offset. Look for a rise from
// each foot's own swing minimum before letting the optimizer transfer load.
class CanterStartupSupport {
public:
    using FootForces = std::array<int16_t, 4>;
    enum class State { Retaining, AwaitingLoad, Confirmed, TimedOut, Unloading, UnloadTimedOut };

    void begin(double startPhase, double swingStart, double touchdown,
               const FootForces &standingForce, uint32_t feedbackTick) {
        _phase = startPhase;
        _swingStart = swingStart;
        _touchdown = touchdown;
        _standingForce = _swingMinimum = standingForce;
        _lastFeedbackTick = feedbackTick;
        _waitTime = 0;
        _unloadTime = 0;
        _loadedSamples = 0;
        _unloadedSamples = 0;
        _liftConfirmed = false;
        _state = State::Retaining;
    }

    void advance(double elapsed, const FootForces &force, bool fresh, uint32_t tick) {
        if (_state == State::TimedOut || _state == State::UnloadTimedOut) return;
        if (_state == State::Confirmed) {
            _phase += elapsed;
            return;
        }

        const bool newSample = fresh && tick != _lastFeedbackTick;
        if (newSample) _lastFeedbackTick = tick;
        const double nextPhase = _phase + elapsed;
        if (!_liftConfirmed && nextPhase >= _swingStart) {
            _unloadTime += nextPhase - _swingStart;
            _phase = _swingStart;
            _state = State::Unloading;
            if (_unloadTime >= .180) {
                _state = State::UnloadTimedOut;
            } else if (_unloadTime >= .080 && newSample) {
                _unloadedSamples = unloaded(force) ? _unloadedSamples + 1 : 0;
                if (_unloadedSamples >= 3) {
                    _liftConfirmed = true;
                    _swingMinimum = force;
                    _state = State::Retaining;
                }
            }
            return;
        }
        if (_state == State::Retaining && nextPhase < _touchdown) {
            _phase = nextPhase;
            if (newSample && _liftConfirmed) {
                for (int leg : {0, 3}) _swingMinimum[leg] = std::min(_swingMinimum[leg], force[leg]);
            }
            return;
        }

        _waitTime += nextPhase - _touchdown;
        _phase = _touchdown;
        _state = State::AwaitingLoad;
        if (_waitTime >= .040) {
            _state = State::TimedOut;
        } else if (newSample) {
            _loadedSamples = loaded(force, 0) && loaded(force, 3) ? _loadedSamples + 1 : 0;
            if (_loadedSamples >= 3) _state = State::Confirmed;
        }
    }

    double phase() const { return _phase; }
    State state() const { return _state; }
    double unloadFraction() const {
        const double u = std::min(1., _unloadTime / .080);
        return u * u * (3. - 2. * u);
    }
    double unloadRate() const {
        const double u = std::min(1., _unloadTime / .080);
        return 6. * u * (1. - u) / .080;
    }
    bool retainingRightRear() const {
        return _state == State::Retaining || _state == State::AwaitingLoad || _state == State::Unloading;
    }

private:
    bool unloaded(const FootForces &force) const {
        // This Go1's air readings, in FR, FL, RR, RL order (foot-force-20261125-154444).
        constexpr FootForces air{{73, 88, 88, 88}};
        for (int leg = 0; leg < 4; ++leg) {
            const int standingLoad = _standingForce[leg] - air[leg];
            const int currentLoad = force[leg] - air[leg];
            if (standingLoad <= 20) return false;
            const bool lifting = leg == 0 || leg == 3;
            // First diagonal swing requires a 53% drop from the standing signal.
            if (lifting && currentLoad > .47 * standingLoad) return false;
            if (!lifting && currentLoad < .50 * standingLoad) return false;
        }
        return true;
    }

    bool loaded(const FootForces &force, int leg) const {
        const int unloading = _standingForce[leg] - _swingMinimum[leg];
        return unloading >= 20 && force[leg] - _swingMinimum[leg] >= std::max(20.0, .20 * unloading);
    }

    double _phase = 0, _swingStart = 0, _touchdown = 0, _waitTime = 0, _unloadTime = 0;
    FootForces _standingForce{}, _swingMinimum{};
    uint32_t _lastFeedbackTick = 0;
    int _loadedSamples = 0, _unloadedSamples = 0;
    bool _liftConfirmed = false;
    State _state = State::Retaining;
};

#endif
