#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <type_traits>

namespace rocos {
class HardwareInterface;
namespace trace { struct Cycle; }
struct CycleSampler {
    static void sample(HardwareInterface* hardware, trace::Cycle& cycle) noexcept;
};
}

namespace rocos::trace {
// One session per rocosAppMain, outlives Robot and every request/control worker.
struct Session {
    Session();
    ~Session();
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
};

uint64_t nowNs() noexcept;
uint64_t requestId() noexcept;
void setRequestId(uint64_t id) noexcept;
void requestStarted(const std::string& method, const std::string& path);
void requestFinished(const std::string& path, const std::string& body,
                     int status, const std::string& response);
void scriptFinished(const char* status, int code);
void heartbeat(bool lost);

struct StateLogger {
    const char* event = "";
    const char* state = "ERROR_STATE";
    int code = 0;
    uint64_t started = 0, origin = 0, motion = 0;

    void record(const char* from, const char* to, bool accepted) noexcept;

    template<class SM, class From, class To>
    void log_state_change(const From& from, const To& to) noexcept {
        record(from.c_str(), to.c_str(), true);
    }
    template<class SM, class... Args> void log_process_event(const Args&...) {}
    template<class SM, class... Args> void log_guard(const Args&...) {}
    template<class SM, class... Args> void log_action(const Args&...) {}
};

// Linux little-endian. Invalid/unmapped joint values are NaN, never synthetic zeros.
// Only the first count joints are serialized, in model order.
struct Joint {
    double reference, command, position_target, velocity_target, torque_target;
    double position, velocity, torque, load, following_error;
    double status_word, mode;
};
struct Cycle {
    uint64_t mono_ns, unix_us, sequence, motion_id, request_id, source_us, heartbeat_ns;
    uint64_t interval_ns, plan_ns, controller_ns, output_ns, total_ns;
    uint32_t dt_us, count;
    int32_t result;
    uint32_t flags;
    char state[16];
    Joint joints[50];
};
static_assert(std::is_trivially_copyable_v<Cycle> && sizeof(Joint) == 96);
static_assert(offsetof(Cycle, joints) == 128);

Cycle* beginCycle() noexcept;
void endCycle(Cycle& cycle, int result) noexcept;
} // namespace rocos::trace
