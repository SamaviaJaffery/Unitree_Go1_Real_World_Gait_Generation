#if defined(COMPILE_WITH_REAL_ROBOT) && defined(ROBOT_TYPE_Go1)

#include "interface/IOSDK.h"

#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <poll.h>
#include <thread>
#include <unistd.h>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono;

volatile std::sig_atomic_t interrupted = 0;

void interruptDiagnostic(int) { interrupted = 1; }

struct Stage {
    const char *label;
    const char *instruction;
};

constexpr std::array<Stage, 3> stages{{
    {"air_before", "Use the rig to keep all four feet visibly clear of the floor."},
    {"light_contact", "Lower the rig until all four feet touch and take some weight. Keep the rig supporting the Go1."},
    {"air_after", "Raise the rig until all four feet are visibly clear again."}
}};

int recordFootForces(IOInterface &io, std::ostream &output, int inputFd, milliseconds captureTime) {
    LowlevelCmd passive;
    for (auto &motor : passive.motorCmd) {
        motor.mode = 10;
        motor.Kd = 3;  // Hardware passive damping. Position gain and feedforward torque stay zero.
    }
    LowlevelState state;
    output << "elapsed_s,stage,go1_feedback_tick,foot_force_raw_FR,foot_force_raw_FL,"
              "foot_force_raw_RR,foot_force_raw_RL\n";
    const auto start = Clock::now();
    auto lastFeedback = start;
    auto captureStart = start;
    bool feedbackSeen = false, capturing = false;
    uint32_t lastTick = 0;
    size_t stage = 0;
    const auto prompt = [&] {
        std::cout << stages[stage].instruction << " Press Enter when ready." << std::endl;
    };

    while (!interrupted && stage < stages.size()) {
        const auto nextCycle = Clock::now() + milliseconds(2);
        io.sendRecv(&passive, &state);
        const auto now = Clock::now();
        const bool fresh = state.go1FeedbackFresh && (!feedbackSeen || state.go1FeedbackTick != lastTick);
        if (fresh) {
            lastFeedback = now;
            lastTick = state.go1FeedbackTick;
            if (!feedbackSeen) {
                feedbackSeen = true;
                prompt();
            }
        }
        if ((!feedbackSeen && now - start >= seconds(5)) ||
            (feedbackSeen && now - lastFeedback >= seconds(1))) {
            std::cerr << "Foot force diagnostic stopped because fresh Go1 feedback was unavailable.\n";
            return 1;
        }
        if (capturing && now - captureStart >= captureTime) {
            output.flush();
            if (!output) return 1;
            capturing = false;
            if (++stage == stages.size()) break;
            prompt();
        }

        pollfd input{inputFd, POLLIN, 0};
        const int ready = poll(&input, 1, 0);
        if (ready < 0 && errno != EINTR) return 1;
        if (ready > 0) {
            if (!(input.revents & POLLIN)) return 1;
            std::array<char, 64> keys;
            const ssize_t count = read(inputFd, keys.data(), keys.size());
            if (count == 0 || (count < 0 && errno != EINTR)) return 1;
            for (ssize_t i = 0; i < count; ++i) {
                if (keys[i] == '\n' && feedbackSeen && !capturing) {
                    capturing = true;
                    captureStart = now;
                    std::cout << "Recording " << stages[stage].label << ". Hold the rig still." << std::endl;
                }
            }
        }
        if (capturing && fresh) {
            output << duration<double>(now - start).count() << ',' << stages[stage].label
                   << ',' << state.go1FeedbackTick;
            for (int value : state.go1FootForce) output << ',' << value;
            output << '\n';
            if (!output) return 1;
        }
        std::this_thread::sleep_until(nextCycle);
    }
    return interrupted ? 130 : 0;
}
}

int runGo1FootForceDiagnostic(const char *path) {
    std::ofstream output(path);
    if (!output) {
        std::cerr << "Could not open foot force CSV: " << path << std::endl;
        return 1;
    }
    std::signal(SIGINT, interruptDiagnostic);
    std::signal(SIGTERM, interruptDiagnostic);
    IOSDK io;
    const int result = recordFootForces(io, output, STDIN_FILENO, seconds(3));
    output.close();
    std::cout << "Foot force CSV: " << path << std::endl;
    return output ? result : 1;
}

#endif
