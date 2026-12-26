#pragma once
#include <librocos/streaming.h>
#include <fstream>
#include <atomic>
#include <iomanip>
#include <iostream>
#include <thread>
#include <vector>
#include <stdexcept>

using namespace librocos;
using namespace std::chrono_literals;
using rocos::stream::Now;
// The SDK callback only queues snapshots. A slow filesystem must not
// stop model feedback. Declare this before the observer to join it last.
class ObservationLog {
    std::ofstream log;
    std::array<Observation, 1024> buffer{};
    std::atomic<uint64_t> head{0}, tail{0};
    std::atomic<bool> done{false};
    std::thread worker;

    void write(const Observation& x) {
        const auto& s = x.state;
        log << x.received_ns << ',' << x.instance << ',' << s.session << ',' << s.cycle << ',' << x.sequence
            << ',' << s.stamp << ',' << s.received << ',' << s.planned << ',' << s.applied << ','
            << int(s.phase) << ',' << int(s.reason) << ',' << s.feedback_valid << ',' << s.output_valid << ','
            << s.target.dof << ',' << s.target.has_dq << ',' << s.source_us << ',' << s.submitted
            << std::setprecision(17);
        for (auto a : {&s.actual, &s.velocity, &s.torque, &s.target.q, &s.target.dq, &s.ref.q, &s.ref.v,
                       &s.ref.a, &s.cmd})
            for (auto q : *a) log << ',' << q;
        log << '\n';
    }

   public:
    explicit ObservationLog(const std::string& path) : log(path) {
        if (!log) throw std::runtime_error("open observation log failed");
        worker = std::thread([this] {
            for (;;) {
                const bool stopping = done.load();
                auto t = tail.load();
                if (t < head.load()) {
                    write(buffer[t % buffer.size()]);
                    tail = t + 1;
                } else if (stopping)
                    return;
                else
                    std::this_thread::sleep_for(2ms);
            }
        });
    }
    void push(const Observation& x) {
        auto h = head.load();
        if (h - tail.load() >= buffer.size()) throw std::runtime_error("observation logger overflow");
        buffer[h % buffer.size()] = x;
        head = h + 1;
    }
    ~ObservationLog() {
        done = true;
        worker.join();
    }
};

struct Reader {
    ObservationLog log;
    StreamingObserver observer;
    Observation last;
    Reader(int port, const std::string& arm, const std::string& label)
        : log(label + "-" + (arm.empty() ? "single" : arm) + ".csv"),
          observer({port, arm}, [this](const Observation& x) { log.push(x); }) {}
    bool fresh(uint64_t session) {
        auto status = observer.tryReadLatest(last);
        const auto& s = last.state;
        return (status == ReadStatus::Updated || status == ReadStatus::Unchanged) && s.session == session &&
               s.cycle && s.feedback_valid && s.output_valid && s.target.dof == 7 &&
               Now() - s.stamp < 100000000 && s.phase <= rocos::stream::Phase::EndBrake;
    }
};
inline std::vector<std::string> arms(const std::string& mode) {
    if (mode == "pair" || mode == "both") return {"left", "right"};
    if (mode == "single") return {""};
    if (mode == "left" || mode == "right") return {mode};
    throw std::invalid_argument("expected single, left, right, both or pair");
}
