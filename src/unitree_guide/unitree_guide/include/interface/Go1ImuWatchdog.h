#ifndef GO1_IMU_WATCHDOG_H
#define GO1_IMU_WATCHDOG_H

#include <array>
#include <chrono>
#include <cmath>

class Go1ImuWatchdog {
public:
    using Clock = std::chrono::steady_clock;
    using Quaternion = std::array<float, 4>;
    using Gyroscope = std::array<float, 3>;

    void update(Clock::time_point now, const Quaternion *quaternion, const Gyroscope *gyroscope) {
        if (_fault) return;

        const auto timeout = std::chrono::milliseconds(100);
        if (_received && now - _lastPacket >= timeout) {
            _fault = "no fresh Go1 feedback for 100 ms";
            return;
        }
        if (_received && now - _lastImuChange >= timeout) {
            _fault = "Go1 attitude and gyro unchanged for 100 ms";
            return;
        }
        if (!quaternion) return;

        double normSquared = 0;
        for (double value : *quaternion) normSquared += value * value;
        if (!std::isfinite(normSquared) || normSquared == 0) {
            _fault = "invalid Go1 IMU quaternion";
            return;
        }
        for (float value : *gyroscope) {
            if (!std::isfinite(value)) {
                _fault = "invalid Go1 gyro data";
                return;
            }
        }

        _lastPacket = now;
        if (!_received || *quaternion != _quaternion || *gyroscope != _gyroscope) {
            _changing = _received;
            _lastImuChange = now;
            _quaternion = *quaternion;
            _gyroscope = *gyroscope;
        }
        _received = true;
    }

    bool ready() const { return _changing && !_fault; }
    const char *fault() const { return _fault; }

private:
    Clock::time_point _lastPacket{}, _lastImuChange{};
    Quaternion _quaternion{};
    Gyroscope _gyroscope{};
    bool _received = false, _changing = false;
    const char *_fault = nullptr;
};

#endif
