#include "../src/log_manager.hpp"
// Standalone simulation fixture. No HTTP server, no other output controller.
#include "../src/app_config.hpp"
#include "../src/streaming/streaming_session.hpp"
#include "../src/streaming/wire.hpp"
#include <filesystem>
#include <fstream>
#include <thread>
#include <iostream>
#include <random>
#include <vector>
#include <unistd.h>

namespace fs = std::filesystem;
using namespace rocos::stream;
using namespace std::chrono_literals;

namespace {
void require(bool ok, const std::string& why) {
    if (!ok) throw std::runtime_error(why);
}
template <typename Predicate>
void await(Predicate ready) {
    auto deadline = Now() + 3000000000;
    while (!ready()) {
        require(Now() < deadline, "condition timed out");
        std::this_thread::sleep_for(1ms);
    }
}

struct Run {
    rocos::Robot& robot;
    std::shared_ptr<Session> session;
    std::ofstream trace;
    Point origin;
    uint64_t seq = 0;
    bool stopped = false;
    explicit Run(rocos::Robot& robot, uint64_t id)
        : robot(robot), trace("internal-" + std::to_string(id) + ".bin", std::ios::binary) {
        require(bool(trace), "trace not available");
        require(robot.StartStreamingServo(id, INT64_MAX, session) == rocos::Result::NoError,
                "start rejected");
        await([&] { return session->latest().feedback_valid; });
        require(session->log && session->limits.dof == 7, "fixture requires seven axes and tracing");
        origin = session->latest().ref;
    }
    void drain() {
        Snapshot s;
        while (session->log->pop(s)) {
            wire::Encoder e(wire::State, 0, s.session);
            e.put(0);
            e.put(s.cycle);
            e.state(s);
            auto& data = e.finish();
            trace.write(data.data(), data.size());
        }
        require(trace.good() && !session->log->drops, "incomplete trace");
    }
    void send(const Point& p, bool dq = false) {
        Target t;
        t.dof = 7;
        t.seq = ++seq;
        t.q = p.q;
        t.dq = p.v;
        t.has_dq = dq;
        t.sampled = Now();
        auto accepted = session->Submit(t);
        drain();
        require(accepted, "target rejected at " + std::to_string(seq));
    }
    void finish(Reason expected = Reason::Stop) {
        if (expected == Reason::Stop)
            require(robot.StopStreamingServo(session->id) == rocos::Result::NoError, "stop rejected");
        await([&] {
            drain();
            return robot.GetStateString() == "STOPPED";
        });
        drain();
        auto x = session->latest();
        require(x.reason == expected && x.phase == Phase::Finished && x.output_valid && x.feedback_valid,
                "unexpected terminal state " + std::to_string(int(x.reason)));
        // STOPPED means that the command is holding. Reacquire only after the
        // simulated drives themselves meet the same velocity guard as Reset.
        unsigned settled = 0;
        await([&] {
            rocos::FeedbackSnapshot feedback;
            auto valid = robot.hardware->ReadFeedbackSnapshot(feedback) == rocos::Result::NoError &&
                         feedback.velocity.data.cwiseAbs().maxCoeff() < session->config.start_velocity;
            settled = valid ? settled + 1 : 0;
            return settled >= 10;
        });
        stopped = true;
        std::cout << "session " << x.session << " cycles " << x.cycle << " sent " << seq << " applied "
                  << x.applied << " reason " << int(x.reason) << std::endl;
    }
    ~Run() {
        if (!stopped) session->stop(Reason::Stop);
    }
};
void verify(const rocos::AppConfig& config, int bus, int pid) {
    require(config.robot.simulated_master && config.robot.composed_configuration &&
                config.robot.streaming.enabled && config.robot.ecat_id == bus && bus >= 100000000 &&
                config.robot.master_cycle_us == 1000 && config.robot.master_state == "op",
            "unsafe fixture");
    auto proc = fs::path("/proc") / std::to_string(pid);
    require(fs::read_symlink(proc / "exe").filename() == "rocos_mujoco_sim", "wrong simulator process");
    std::ifstream status(proc / "status");
    std::string tag, line;
    int parent = 0;
    while (std::getline(status, line))
        if (line.rfind("PPid:", 0) == 0) parent = std::stoi(line.substr(5));
    require(parent == getppid(), "unowned simulator");
    std::ifstream maps(proc / "maps");
    std::string expected = "/dev/shm/ecm_v2_" + std::to_string(bus);
    while (std::getline(maps, line))
        if (line.size() >= expected.size() &&
            line.compare(line.size() - expected.size(), expected.size(), expected) == 0)
            return;
    throw std::runtime_error("simulator master identity mismatch");
}
}  // namespace

int main(int argc, char** argv) try {
    require(argc == 7, "runner CONFIG BUS SIM_PID MODE SECONDS SEED");
    auto cfg = rocos::AppConfig::load(argv[1]);
    auto bus = std::stoi(argv[2]), pid = std::stoi(argv[3]);
    verify(cfg, bus, pid);
    auto mode = std::string(argv[4]);
    double seconds = std::stod(argv[5]);
    require(seconds >= 1 && seconds <= 7200, "invalid duration");
    std::mt19937 rng(std::stoul(argv[6]));
    rocos::LogManager::configure(cfg.logging);
    cfg.validateResources();
    {
        rocos::Robot robot(cfg.robot);
        require(robot.getJointNum() == 7 && robot.GetStateString() == "IDLE", "not idle");
        uint64_t last = 0;
        for (int i = 0; i < 20; ++i) {
            std::this_thread::sleep_for(100ms);
            rocos::FeedbackSnapshot s;
            require(robot.hardware->ReadFeedbackSnapshot(s) == rocos::Result::NoError &&
                        s.source_time_us > last && s.position.data.allFinite() && !robot.IsEnabled(),
                    "invalid IDLE");
            last = s.source_time_us;
        }
        verify(cfg, bus, pid);
        require(robot.SetEnabled() == rocos::Result::NoError, "enable failed");
        std::this_thread::sleep_for(500ms);
        if (mode == "initial") {
            Run waiting(robot, 1);
            waiting.finish(Reason::FirstTimeout);
        }
        if (mode == "boundaries") {
            unsigned id = 10;
            for (int gap : {100, 249, 250, 251, 500}) {
                Run test(robot, ++id);
                auto p = test.origin;
                p.q[5] += .025;
                test.send(p);
                auto stamp = Now();
                std::this_thread::sleep_for(std::chrono::milliseconds(gap));
                auto elapsed = Now() - stamp;
                auto reason = test.session->check(Now());
                std::cout << "gap " << gap << " elapsed_ns " << elapsed << " reason " << int(reason)
                          << std::endl;
                if (elapsed >= 250000000) require(reason == Reason::Expired, "TTL extended");
                if (gap == 100) require(reason == Reason::None, "premature TTL");
                if (reason == Reason::None) {
                    test.finish();
                } else {
                    test.finish(Reason::Expired);
                }
            }
        }
        if (mode == "lifecycle") {
            for (int i = 0; i < 5; ++i) {
                Run test(robot, 20 + i);
                auto p = test.origin;
                p.q[5] += (i % 2 ? 0. : .04);
                test.send(p);
                std::this_thread::sleep_for(50ms);
                require(robot.EnableRci() != rocos::Result::NoError, "RCI preempted streaming");
                require(robot.MoveJ(rocos::JntArray(7)) != rocos::Result::NoError,
                        "MoveJ preempted streaming");
                test.finish();
            }
        }
        std::vector<std::pair<int, double>> actions;
        if (mode == "replay") {
            std::ifstream file("actions.csv");
            int ms;
            double q;
            char comma;
            while (file >> ms >> comma >> q) {
                require(comma == ',' && std::abs(q) <= .15 &&
                            (actions.empty() ? ms == 0 : ms > actions.back().first),
                        "bad replay point");
                actions.emplace_back(ms, q);
            }
            require(file.eof() && !actions.empty(), "invalid actions.csv");
        }
        if (mode == "terminal") {
            Run first(robot, 31);
            auto point = first.origin;
            point.q[5] += .006;
            point.v[5] = .04;
            first.send(point, true);
            await([&] { return first.session->latest().phase == Phase::Holding; });
            auto hold = first.session->latest();
            require(hold.ref.q[5] > point.q[5] && std::abs(hold.ref.v[5]) < 1e-8,
                    "terminal velocity did not lead to a stopped hold");
            first.send(point, true);
            std::this_thread::sleep_for(20ms);
            auto repeated = first.session->latest();
            require(repeated.replans == 1 && repeated.applied == 2 && repeated.ref.q == hold.ref.q,
                    "unchanged terminal target started another trajectory");
            std::cout << "EndBrake distance " << hold.ref.q[5] - point.q[5] << std::endl;
            first.finish();
        }
        Run r(robot, 2);
        auto start = Now();
        auto next = start;
        bool silence = false;
        while (Now() - start < int64_t(seconds * 1e9)) {
            std::this_thread::sleep_until(
                std::chrono::steady_clock::time_point(std::chrono::nanoseconds(next)));
            const auto now = Now();
            const auto t = (now - start) * 1e-9;
            Point p = r.origin;
            bool dq = false;
            int interval = 50;
            if (mode == "loss") {
                if (r.session->closed || robot.GetStateString() == "ERROR_STATE") break;
                p.q[5] += .025 * std::sin(2 * t);
            } else if (mode == "peak") {
                auto stage = unsigned(t / 1.3);
                if (stage < 21) p.q[stage / 3] += (stage % 3 == 0 ? .7 : stage % 3 == 1 ? -.7 : 0.);
            } else if (mode == "replay") {
                if (r.seq == actions.size()) break;
                auto [ms, q] = actions[r.seq];
                std::this_thread::sleep_until(std::chrono::steady_clock::time_point(
                    std::chrono::nanoseconds(start + int64_t(ms) * 1000000)));
                p.q[5] += q;
                interval = 0;
            } else if (mode == "initial" || mode == "boundaries" || mode == "lifecycle") {
                // zero displacement, refresh TTL without restarting the planner
            } else if (mode == "steps") {
                unsigned stage = unsigned(t / 2);
                if (stage < 28)
                    p.q[stage / 4] += (stage % 2 ? -1 : 1) * (stage % 4 < 2 ? .05 : .15);
                else
                    for (int i = 0; i < 7; ++i) p.q[i] += (i % 2 ? -1 : 1) * .02 * (i + 1);
            } else if (mode == "reverse") {
                p.q[5] += int(t / .27) % 2 ? .15 : -.15;
                interval = 10;
            } else if (mode == "terminal") {
                if (!r.seq) {
                    p.q[5] += .006;
                    p.v[5] = .04;
                    r.send(p, true);
                    await([&] { return r.session->latest().phase == Phase::EndBrake; });
                    std::cout << "replan in EndBrake cycle " << r.session->latest().cycle << std::endl;
                }
                p = r.origin;
                p.q[5] -= .004;
            } else if (mode == "gap") {
                p.q[5] += .15;
                if (t > .1) {
                    silence = true;
                    break;
                }
            } else if (mode == "sweep" || mode == "rates" || mode == "jitter" || mode == "soak") {
                double w = 1.5707963267948966;
                double amp = .1, phase_time = t;
                if (mode == "rates") {
                    const int hz[] = {10, 20, 50, 100, 120};
                    auto stage = unsigned(t / 20) % 10;
                    dq = stage >= 5;
                    interval = 1000000 / hz[stage % 5];
                } else if (mode == "sweep") {
                    const double hz[] = {.25, .5, 1, 1.5, 2};
                    double offset = t;
                    unsigned stage = 0;
                    while (stage < 9 && offset >= 10 / hz[stage % 5]) {
                        offset -= 10 / hz[stage % 5];
                        ++stage;
                    }
                    dq = stage >= 5;
                    phase_time = offset;
                    w = 6.283185307179586 * hz[stage % 5];
                    amp =
                        std::min({amp, .8 * r.session->limits.v[5] / w, .8 * r.session->limits.a[5] / (w * w),
                                  .8 * r.session->limits.j[5] / (w * w * w)});
                    interval = 10;
                } else {
                    dq = int(t) % 2;
                    interval = int(t / 3) % 2 ? 10 : 50;
                    if (mode == "jitter") {
                        interval = (t < 60 ? 50 : 10);
                        interval = int(interval * std::uniform_real_distribution<double>(.7, 1.3)(rng));
                        if (r.seq % 20 == 19) interval *= 2;
                    }
                }
                for (unsigned i = 0; i < 7; ++i) {
                    if (mode != "sweep" && i != 5) continue;
                    p.q[i] += amp * std::sin(w * phase_time);
                    p.v[i] = amp * w * std::cos(w * phase_time);
                }
            } else
                throw std::runtime_error("unsupported simulation profile");
            if (mode == "loss" && r.session->closed) break;
            r.send(p, dq);
            if (mode == "jitter" && r.seq > 2 && r.seq % 10 == 0) {
                auto previous = r.session->latest().target;
                require(!r.session->Submit(previous), "replay accepted");
                previous.seq = 1;
                require(!r.session->Submit(previous), "out of order accepted");
            }
            next = now + int64_t(interval) * (mode == "rates" ? 1000 : 1000000);
        }
        if (mode == "loss") {
            await([&] { return robot.GetStateString() == "ERROR_STATE"; });
            r.drain();
            auto last = r.session->latest();
            require(r.session->closed && last.applied > 0, "lost feedback not latched");
            std::this_thread::sleep_for(100ms);
            require(r.session->latest().applied == last.applied, "applied after feedback loss");
            std::cout << "ERROR_STATE last source_us " << last.source_us << " applied " << last.applied
                      << " reason " << int(last.reason) << std::endl;
        } else {
            if (mode == "replay" || mode == "terminal") {
                await([&] { return r.session->latest().applied == r.seq; });
                if (mode == "terminal")
                    require(r.session->latest().replans == 2, "EndBrake update was not applied");
            }
            r.finish(silence ? Reason::Expired : Reason::Stop);
            require(robot.SetDisabled() == rocos::Result::NoError, "disable rejected");
            await([&] { return robot.GetStateString() == "IDLE"; });
        }
    }
    rocos::LogManager::shutdown();
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    rocos::LogManager::shutdown();
    return 1;
}
