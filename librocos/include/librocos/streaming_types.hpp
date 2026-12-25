#pragma once
#include <array>
#include <cstdint>
#include <cmath>
#include <chrono>
#include <algorithm>
namespace rocos::stream {
constexpr size_t axes = 7;
using Joints = std::array<double, axes>;
inline int64_t Now() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
enum class Phase : uint8_t { Waiting, Tracking, Holding, EndBrake, StopBrake, Finished, Fault };
enum class Reason : uint8_t {
    None,
    Stop,
    FirstTimeout,
    Expired,
    Lease,
    Peer,
    Infeasible,
    Feedback,
    Output
};
struct Config {
    bool enabled = false;
    int first_command_timeout_ms = 1000, command_timeout_ms = 250;
    int state_hz = 250, max_readers = 4, command_port = 0;
    double velocity_scale = 1, acceleration_scale = 1, jerk_scale = 1;
    double start_error = 0, start_velocity = 0;
    Joints following{};
};
struct Target {
    uint64_t seq = 0;
    int64_t sampled = 0;
    unsigned dof = 0;
    bool has_dq = false;
    Joints q{}, dq{};
};
struct Point {
    Joints q{}, v{}, a{};
};
struct Limits {
    unsigned dof = 0;
    double dt = 0;
    Joints lo{}, hi{}, v{}, a{}, j{}, decel{}, offset{};
    bool valid() const {
        if (!dof || dof > axes || !(dt >= 1e-6 && dt <= 0.1)) return false;
        for (unsigned i = 0; i < dof; ++i) {
            if (!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || lo[i] >= hi[i] ||
                !(v[i] > 0 && a[i] > 0 && j[i] > 0 && decel[i] > 0 && offset[i] >= 0) ||
                !std::isfinite(v[i] + a[i] + j[i] + decel[i] + offset[i]))
                return false;
        }
        return true;
    }
    bool accepts(const Target& t) const {
        if (t.dof != dof || !t.seq) return false;
        for (unsigned i = 0; i < dof; ++i) {
            auto w = t.has_dq ? t.dq[i] : 0.;
            if (!(t.q[i] >= lo[i] && t.q[i] <= hi[i] && std::abs(w) <= v[i])) return false;
            // A nonzero terminal speed needs room to come to rest.
            double u = std::abs(w);
            if (u > 0) {
                double peak = std::min(a[i], std::sqrt(u * j[i]));
                double distance = u * (u / peak + peak / j[i]) / 2;
                if (distance > (w > 0 ? hi[i] - t.q[i] : t.q[i] - lo[i])) return false;
            }
        }
        return true;
    }
};
struct Snapshot {
    uint64_t session = 0, cycle = 0, received = 0, planned = 0, applied = 0, source_us = 0;
    int64_t stamp = 0, submitted = 0;
    uint64_t rejected = 0, covered = 0, replans = 0, plan_ns = 0;
    Target target{};
    Point ref{};
    Joints actual{}, velocity{}, torque{}, cmd{};
    Reason reason = Reason::None;
    Phase phase = Phase::Waiting;
    int error = 0;
    bool feedback_valid = false, output_valid = false;
};
}  // namespace rocos::stream
