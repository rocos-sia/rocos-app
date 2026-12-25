// Offline evidence auditor. Deliberately does not link the production planner.
#include "../src/streaming/wire.hpp"
#include <ruckig/ruckig.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>

using namespace rocos::stream;
namespace {
struct Replay {
    static constexpr double dt = .001;
    ruckig::Ruckig<7> otg{dt};
    ruckig::InputParameter<7> in;
    ruckig::Trajectory<7> path;
    Point reference;
    Target goal;
    Joints v{}, a{};
    bool braking = false, holding = true;
    uint64_t ticks = 0, session = 0, cycle = 0, commands = 0, applied = 0;
    uint64_t last_feedback = 0;
    double err_q = 0, err_cmd = 0, err_v = 0, err_a = 0, peak_j = 0;
    explicit Replay(double jerk, double scale) {
        in.max_velocity.fill(3 * scale * (1 - 1e-9));
        in.max_acceleration.fill(10 * scale);
        in.max_jerk.fill(jerk * scale);
    }
    void check(bool ok, const char* why) {
        if (!ok)
            throw std::runtime_error(std::to_string(session) + " cycle " + std::to_string(cycle) + " " +
                                     why);
    }
    void plan(bool stop) {
        in.current_position = reference.q;
        in.current_velocity = reference.v;
        in.current_acceleration = reference.a;
        in.target_position = stop ? reference.q : goal.q;
        in.target_velocity = stop ? Joints{} : goal.dq;
        in.target_acceleration = {};
        in.control_interface =
            stop ? ruckig::ControlInterface::Velocity : ruckig::ControlInterface::Position;
        in.synchronization = stop ? ruckig::Synchronization::None : ruckig::Synchronization::Time;
        in.duration_discretization =
            stop ? ruckig::DurationDiscretization::Continuous : ruckig::DurationDiscretization::Discrete;
        check(otg.calculate(in, path) == ruckig::Result::Working, "independent plan failed");
        ticks = 0;
        braking = stop;
        holding = false;
    }
    void observe(const Snapshot& x) {
        if (x.session != session) {
            session = x.session;
            check(x.phase == Phase::Waiting, "no initial hold");
            reference = x.ref;
            goal = {};
            v = {};
            a = {};
            last_feedback = cycle = applied = 0;
            holding = true;
            braking = false;
        }
        ++cycle;
        check(x.cycle == cycle && x.source_us > last_feedback, "lost or repeated hardware sample");
        last_feedback = x.source_us;
        check(x.output_valid && x.feedback_valid && x.error == 0 && x.phase != Phase::Fault,
              "invalid output");
        check(x.applied >= applied && x.applied <= x.planned && x.planned <= x.received,
              "sequence mismatch");
        if (x.applied != applied) {
            applied = x.applied;
            ++commands;
        }
        if (x.target.seq && (!goal.seq || x.target.q != goal.q || x.target.dq != goal.dq)) {
            goal = x.target;
            plan(false);
        }
        if (!braking && (x.phase == Phase::StopBrake || x.phase == Phase::Finished ||
                         (holding && goal.dq != Joints{})))
            plan(true);
        const auto previous = reference;
        if (!holding) {
            const auto t = ++ticks * dt;
            holding = t + 1e-12 >= path.get_duration();
            path.at_time(holding ? path.get_duration() : t, reference.q, reference.v, reference.a);
        }
        for (unsigned i = 0; i < 7; ++i) {
            auto estimate_v = (reference.q[i] - previous.q[i]) / dt;
            auto estimate_a = (estimate_v - v[i]) / dt;
            auto jerk = std::abs(estimate_a - a[i]) / dt;
            v[i] = estimate_v;
            a[i] = estimate_a;
            err_q = std::max(err_q, std::abs(x.ref.q[i] - reference.q[i]));
            err_cmd = std::max(err_cmd, std::abs(x.ref.q[i] - x.cmd[i]));
            err_v = std::max(err_v, std::abs(x.ref.v[i] - reference.v[i]));
            err_a = std::max(err_a, std::abs(x.ref.a[i] - reference.a[i]));
            peak_j = std::max(peak_j, jerk);
            check(err_q <= 1e-9 && err_cmd <= 1e-9 && err_v <= 1e-8 && err_a <= 1e-7,
                  "reference mismatch");
            check(std::abs(v[i]) <= in.max_velocity[i] + 1e-10 &&
                      std::abs(a[i]) <= in.max_acceleration[i] + 1e-7 && jerk <= in.max_jerk[i] + 1e-4,
                  "CSP finite differences exceed limits");
        }
    }
};
}  // namespace
int main(int argc, char** argv) try {
    if (argc != 4) throw std::invalid_argument("streaming_replay FILE JERK SCALE");
    std::ifstream input(argv[1], std::ios::binary);
    Replay audit(std::stod(argv[2]), std::stod(argv[3]));
    uint64_t count = 0;
    char buf[wire::max_size];
    Phase phase = Phase::Waiting;
    while (input.peek() != EOF) {
        if (!input.read(buf, 8)) throw std::runtime_error("truncated header");
        size_t n = 256 * uint8_t(buf[6]) + uint8_t(buf[7]);
        if (n < 40 || n > sizeof(buf) || !input.read(buf + 8, n - 8))
            throw std::runtime_error("truncated cycle");
        wire::Decoder d(buf, n);
        d.get();
        d.get();
        auto s = d.state();
        audit.observe(s);
        phase = s.phase;
        ++count;
    }
    if (!count || phase != Phase::Finished) throw std::runtime_error("missing terminal sample");
    std::cout << std::setprecision(12) << "cycles=" << count << " applied=" << audit.commands
              << " max_q=" << audit.err_q << " max_cmd=" << audit.err_cmd << " max_v=" << audit.err_v
              << " max_a=" << audit.err_a << " peak_diff_jerk=" << audit.peak_j << '\n';
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
