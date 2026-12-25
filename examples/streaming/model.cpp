#include "common.hpp"
#include <random>

int main(int argc, char** argv) try {
    if (argc < 5 || argc > 7)
        throw std::invalid_argument("model PORT ARM SECONDS q|dq|mixed [seed] [pause|crash]");
    int port = std::stoi(argv[1]);
    std::string mode = argv[2], shape = argv[4];
    int64_t duration = std::stod(argv[3]) * 1e9;
    std::mt19937 rng(argc >= 6 ? std::stoul(argv[5]) : 42);
    if (duration <= 0 || (shape != "q" && shape != "dq" && shape != "mixed"))
        throw std::invalid_argument("bad arguments");
    arms(mode);
    Reader reader(port, "", "model");
    StreamingClient writer({port, ""});
    std::ofstream sent("send.csv");
    if (!sent) throw std::runtime_error("cannot log targets");
    auto id = writer.start();
    auto deadline = Now() + 800000000;
    while (!reader.fresh(id)) {
        if (Now() >= deadline) throw std::runtime_error("no valid initial feedback");
        std::this_thread::sleep_for(1ms);
    }
    const auto origin = reader.last.state.ref.q;
    const auto start = Now();
    int64_t next = start;
    for (uint64_t n = 1; Now() - start < duration; ++n) {
        std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(next)));
        const auto stamp = Now();
        if (!reader.fresh(id)) throw std::runtime_error("invalid, stale or stopping feedback");
        JointTarget a;
        a.seq = n;
        a.sampled = stamp;
        a.dof = 7;
        a.q = origin;
        const auto phase = ((stamp - start) / 3000000000LL) % 3;
        a.has_dq = shape == "dq" || (shape == "mixed" && phase != 0);
        double amp = .028, omega = 2.3, angle = omega * (stamp - start) * 1e-9;
        a.q[5] += amp * std::sin(angle);
        if (a.has_dq && !(shape == "mixed" && phase == 2))
            a.dq[5] = amp * omega * std::cos(angle);
        writer.sendJointTarget(a);
        sent << 0 << ',' << id << ',' << n << ',' << stamp << ',' << Now() << ','
             << reader.last.state.cycle << ',' << a.has_dq << std::setprecision(17);
        for (auto q : a.q) sent << ',' << q;
        for (auto v : a.dq) sent << ',' << v;
        sent << '\n';
        int ms = n % 8 == 1 ? 10 : n % 8 == 2 ? 50 : std::uniform_int_distribution<int>(13, 47)(rng);
        next = stamp + int64_t(ms) * 1000000;
    }
    if (argc == 7 && std::string(argv[6]) == "crash") {
        sent.flush();
        std::_Exit(0);
    }
    if (argc == 7 && std::string(argv[6]) == "pause") std::this_thread::sleep_for(750ms);
    const auto stopping = Now();
    writer.stop();
    const auto acknowledged = Now();
    sent.flush();
    std::cout << "stop_requested_ns=" << stopping << " stop_ack_ns=" << acknowledged << '\n';
    if (!writer.waitStopped(3s)) throw std::runtime_error("stop not confirmed");
    std::cout << reader.observer.status() << '\n';
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
