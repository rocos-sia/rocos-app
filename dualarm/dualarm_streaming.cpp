#include "dualarm_streaming.h"
#include "pair_completion.hpp"
#include <thread>

namespace librocos::dualarm {
FinishResult Client::finishPair(StreamingObserver& left, StreamingObserver& right,
                                std::chrono::milliseconds confirm, std::chrono::milliseconds settle) {
    if (!last_pair_) throw std::logic_error("no pair was sent");
    const auto end = std::chrono::steady_clock::now() + confirm;
    PairObservation sample;
    bool confirmed = false;
    do {
        if (!readPair(left, right, session_, sample)) break;
        confirmed = sample.applied(session_, last_pair_);
        if (confirmed || std::chrono::steady_clock::now() >= end) break;
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    } while (std::chrono::steady_clock::now() < end);
    stop();
    if (!waitStopped(settle)) return {confirmed, false, false};
    const auto a = nlohmann::json::parse(left.status());
    const auto b = nlohmann::json::parse(right.status());
    const rocos::dualarm::PairCompletion result(a, b);
    const bool ours = result.session == session_ && a.at("arm") == 1 && b.at("arm") == 2 &&
                      a.at("instance") != b.at("instance");
    return {confirmed, ours && result.stopped,
            ours && confirmed && result.normal && result.complete == last_pair_};
}
}  // namespace librocos::dualarm
