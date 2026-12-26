// Fault fixture for the installed SDK. Block just one receive callback while
// the command socket, HTTP heartbeats and the independent observer remain up.
#include "common.hpp"
#include <dualarm_streaming.h>
#include <atomic>

int main(int argc, char** argv) try {
    if (argc != 3) throw std::invalid_argument("stale_probe PORT single|pair");
    int port = std::stoi(argv[1]);
    const std::string mode = argv[2];
    if (mode != "single" && mode != "pair") throw std::invalid_argument("expected single or pair");
    auto names = arms(mode);
    std::atomic<bool> stall{false};
    std::vector<std::unique_ptr<StreamingObserver>> readers;
    for (const auto& side : names) {
        readers.emplace_back(new StreamingObserver({port, side}, [&, side](const Observation&) {
            if (side == names.back() && stall.exchange(false)) std::this_thread::sleep_for(300ms);
        }));
    }
    librocos::dualarm::Client writer({port, mode == "pair" ? mode : ""});
    auto id = writer.start();
    JointTarget t[2];
    auto start = Now();
    bool injected = false;
    for (uint64_t seq = 1; Now() - start < 2500000000LL;) {
        bool ready = true;
        for (size_t i = 0; i < readers.size(); ++i) {
            Observation x;
            auto result = readers[i]->tryReadLatest(x);
            if (result == ReadStatus::Stale && injected && i == readers.size() - 1) {
                auto age = Now() - x.state.stamp;
                writer.stop();
                if (!writer.waitStopped(2s)) throw std::runtime_error("stop not confirmed");
                std::cout << "stale age_ns=" << age << " last_sent=" << seq - 1 << std::endl;
                return 0;
            }
            if ((result != ReadStatus::Updated && result != ReadStatus::Unchanged) || x.state.session != id ||
                !x.state.feedback_valid || !x.state.output_valid) {
                if (seq > 1) throw std::runtime_error("unexpected observation failure");
                ready = false;
                break;
            }
            if (seq == 1) {
                t[i].dof = 7;
                t[i].q = x.state.ref.q;
            }
        }
        if (!ready) {
            std::this_thread::sleep_for(2ms);
            continue;
        }
        auto stamp = Now();
        if (!injected && stamp - start > 1000000000) injected = stall = true;
        for (auto& a : t) {
            a.seq = seq;
            a.sampled = stamp;
            a.q[5] = .015 * std::sin((stamp - start) * 4.e-9);
        }
        if (mode == "pair")
            writer.sendPair(t[0], t[1]);
        else
            writer.sendJointTarget(t[0]);
        ++seq;
        std::this_thread::sleep_for(20ms);
    }
    throw std::runtime_error("expected stale status");
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
