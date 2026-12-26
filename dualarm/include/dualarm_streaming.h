#pragma once
#include <librocos/streaming.h>
#include <chrono>
#include <stdexcept>

namespace librocos::dualarm {
inline constexpr uint8_t kPairCommand = 2;

// These are independent samples. Only matching session IDs and two successful
// submissions can confirm a pair. Arrival at the physical target is separate.
struct PairObservation {
    Observation left{}, right{};

    bool valid(uint64_t session, int64_t now = rocos::stream::Now()) const {
        auto usable = [&](const Observation& x) {
            const auto& s = x.state;
            return x.instance && x.sequence && s.session == session && s.cycle &&
                   s.feedback_valid && s.output_valid && !s.error &&
                   s.reason == rocos::stream::Reason::None &&
                   s.phase <= rocos::stream::Phase::EndBrake && s.stamp > 0 &&
                   s.stamp <= now && now - s.stamp < 100000000;
        };
        return session && left.instance != right.instance && usable(left) && usable(right);
    }

    bool applied(uint64_t session, uint64_t seq) const {
        return seq && valid(session) && left.state.applied == seq && right.state.applied == seq;
    }
};

inline bool readPair(StreamingObserver& left, StreamingObserver& right,
                     uint64_t session, PairObservation& out) {
    const auto a = left.tryReadLatest(out.left);
    const auto b = right.tryReadLatest(out.right);
    auto ok = [](ReadStatus r) { return r == ReadStatus::Updated || r == ReadStatus::Unchanged; };
    return ok(a) && ok(b) && out.valid(session);
}

struct FinishResult {
    bool final_applied;
    bool stopped;
    bool normal_stop_confirmed;
};

// The single-arm SDK owns UDP, heartbeat, stop and release. This adapter
// supplies the two leases, the group route and the paired target contract.
class Client final : public StreamingClient {
    static std::vector<Lease> leases(const std::string& name) {
        if (name == "pair")
            return {{"left", "X-Rocos-Control-Token"}, {"right", "X-Rocos-Right-Token"}};
        if (name != "left" && name != "right") throw std::invalid_argument("invalid arm");
        return {{name, "X-Rocos-Control-Token"}};
    }
    uint64_t session_ = 0, last_pair_ = 0;
  public:
    explicit Client(StreamEndpoint endpoint)
        : StreamingClient(endpoint, leases(endpoint.arm), endpoint.arm == "pair" ? kPairCommand : 1) {}
    uint64_t start() {
        session_ = StreamingClient::start();
        return session_;
    }
    void sendPair(const JointTarget& left, const JointTarget& right) {
        const JointTarget targets[]{left, right};
        if (!left.seq || left.seq <= last_pair_ || left.sampled <= 0)
            throw std::invalid_argument("pair sequence must increase and sample time must be positive");
        sendTargets(targets, 2);
        last_pair_ = left.seq;
    }

    // Normal completion only. Fault handlers call stop() directly.
    FinishResult finishPair(StreamingObserver& left, StreamingObserver& right,
                            std::chrono::milliseconds confirm = std::chrono::milliseconds(50),
                            std::chrono::milliseconds settle = std::chrono::milliseconds(3000));
};
}  // namespace librocos::dualarm
