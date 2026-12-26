#include "common.hpp"
#include <dualarm_streaming.h>
#include <random>

int main(int argc, char** argv) try {
    if (argc < 5 || argc > 7)
        throw std::invalid_argument("model PORT ARM SECONDS q|dq|mixed [seed] [pause|crash|reject-final]");
    int port = std::stoi(argv[1]);
    std::string mode = argv[2], shape = argv[4];
    int64_t duration = std::stod(argv[3]) * 1e9;
    std::mt19937 rng(argc >= 6 ? std::stoul(argv[5]) : 42);
    if (duration <= 0 || (shape != "q" && shape != "dq" && shape != "mixed"))
        throw std::invalid_argument("bad arguments");
    auto names = arms(mode);
    bool pair = mode == "pair";
    std::vector<std::unique_ptr<Reader>> readers;
    std::vector<std::unique_ptr<librocos::dualarm::Client>> writers;
    std::ofstream sent("send.csv");
    if (!sent) throw std::runtime_error("cannot log targets");
    uint64_t ids[2]{}, seq[2]{};
    for (auto& arm : names) readers.emplace_back(new Reader(port, arm, "model"));
    for (size_t i = 0; i < names.size(); ++i) {
        if (i && pair) {
            ids[i] = ids[0];
            continue;
        }
        writers.emplace_back(new librocos::dualarm::Client({port, pair ? "pair" : names[i]}));
        ids[i] = writers.back()->start();
    }
    rocos::stream::Joints origin[2];
    auto deadline = Now() + 800000000;
    for (size_t i = 0; i < names.size(); ++i) {
        while (!readers[i]->fresh(ids[i])) {
            if (Now() >= deadline) throw std::runtime_error("no valid initial feedback");
            std::this_thread::sleep_for(1ms);
        }
        origin[i] = readers[i]->last.state.ref.q;
    }
    const auto start = Now();
    int64_t next[2] = {start, start};
    while (Now() - start < duration) {
        auto k = writers.size() == 2 && next[1] < next[0] ? 1u : 0u;
        std::this_thread::sleep_until(
            std::chrono::steady_clock::time_point(std::chrono::nanoseconds(next[k])));
        auto stamp = Now();
        auto n = ++seq[k];
        JointTarget t[2];
        auto last = pair ? 2 : k + 1;
        for (unsigned i = k; i < last; ++i) {
            if (!readers[i]->fresh(ids[i]))
                throw std::runtime_error("invalid, stale or stopping feedback on " + names[i]);
            auto& a = t[i];
            a.seq = n;
            a.sampled = stamp;
            a.dof = 7;
            a.q = origin[i];
            a.has_dq = shape == "dq" || (shape == "mixed" && (n & (1u << i)));
            double amp = names[i] == "right" ? -.022 : .028, omega = 2.3,
                   angle = omega * (stamp - start) * 1e-9;
            a.q[5] += amp * std::sin(angle);
            if (shape == "mixed" && mode == "single")
                a.has_dq = ((stamp - start) / 3000000000LL) % 3 != 0;
            if (a.has_dq &&
                !(mode == "single" && shape == "mixed" && ((stamp - start) / 3000000000LL) % 3 == 2))
                a.dq[5] = amp * omega * std::cos(angle);
        }
        if (pair)
            writers[0]->sendPair(t[0], t[1]);
        else
            writers[k]->sendJointTarget(t[k]);
        auto dispatched = Now();
        for (unsigned i = k; i < last; ++i) {
            sent << i << ',' << ids[i] << ',' << n << ',' << stamp << ',' << dispatched << ','
                 << readers[i]->last.state.cycle << ',' << t[i].has_dq << std::setprecision(17);
            for (auto q : t[i].q) sent << ',' << q;
            for (auto v : t[i].dq) sent << ',' << v;
            sent << '\n';
        }
        int ms = (n % 8 == 1 ? 10 : n % 8 == 2 ? 50 : std::uniform_int_distribution<int>(13, 47)(rng));
        if (mode == "both") ms = (k == unsigned(stamp - start >= duration / 2)) ? 50 : 10;
        next[k] = stamp + int64_t(ms) * 1000000;
    }
    if (argc == 7 && std::string(argv[6]) == "crash") {
        sent.flush();
        std::_Exit(0);
    }
    if (argc == 7 && std::string(argv[6]) == "pause") std::this_thread::sleep_for(750ms);
    const auto stopping = Now();
    const bool normal_pair = pair && (argc < 7 || std::string(argv[6]) == "normal" ||
                                      std::string(argv[6]) == "soak" ||
                                      std::string(argv[6]) == "readers");
    const bool reject_final = pair && argc == 7 && std::string(argv[6]) == "reject-final";
    if (reject_final) {
        // Simulation fault injection. The server must discard this expired sample.
        JointTarget a{}, b{};
        a.dof = b.dof = 7;
        a.seq = b.seq = ++seq[0];
        a.sampled = b.sampled = 1;
        a.q = origin[0];
        b.q = origin[1];
        writers[0]->sendPair(a, b);
    }
    if (normal_pair || reject_final) {
        auto result = writers[0]->finishPair(readers[0]->observer, readers[1]->observer);
        std::cout << "final_seq=" << seq[0] << " final_applied=" << result.final_applied
                  << " stopped=" << result.stopped
                  << " normal_stop_confirmed=" << result.normal_stop_confirmed << '\n';
        if (reject_final) {
            if (!result.stopped || result.final_applied || result.normal_stop_confirmed)
                throw std::runtime_error("misreported a rejected final pair");
        } else if (!result.normal_stop_confirmed) {
            throw std::runtime_error("normal pair completion not confirmed");
        }
    } else {
        for (auto& w : writers) w->stop();
    }
    const auto acknowledged = Now();
    sent.flush();
    if (normal_pair || reject_final)
        std::cout << "finish_started_ns=" << stopping << " stopped_ns=" << acknowledged << '\n';
    else
        std::cout << "stop_requested_ns=" << stopping << " stop_ack_ns=" << acknowledged << '\n';
    for (auto& w : writers)
        if (!normal_pair && !reject_final && !w->waitStopped(3s)) throw std::runtime_error("stop not confirmed");
    for (auto& r : readers) std::cout << r->observer.status() << '\n';
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
