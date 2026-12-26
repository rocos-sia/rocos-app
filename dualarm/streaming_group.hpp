#pragma once
#include <streaming/transport.hpp>
#include <array>
#include <atomic>

namespace rocos::dualarm {
// One shared generation. The UDP thread may stage the next packet only
// after both control loops have acknowledged the previous hardware output.
struct PairState {
    std::atomic<bool> stopped{false};
    std::atomic<uint64_t> published{0};
    std::atomic<uint64_t> applied[2]{};
    std::atomic<int64_t> submitted[2]{};
    bool ready() const noexcept {
        const auto seq = published.load();
        return !stopped && applied[0] == seq && applied[1] == seq;
    }
};
class ArmGate final : public stream::CommitGate {
    const std::shared_ptr<PairState> state_;
    const unsigned index_;
  public:
    ArmGate(std::shared_ptr<PairState> state, unsigned index)
        : state_(std::move(state)), index_(index) {
        if (!state_ || index > 1) throw std::invalid_argument("invalid pair member");
    }
    bool released(uint64_t seq) const noexcept override {
        return !state_->stopped && state_->published == seq;
    }
    bool cancelled(int64_t now) const noexcept override {
        const auto& p = *state_;
        const auto seq = p.published.load();
        return p.stopped || (seq && p.applied[index_] == seq && p.applied[1-index_] != seq &&
                             now - p.submitted[index_] > 5000000);
    }
    void cancel() noexcept override { state_->stopped = true; }
    void applied(uint64_t seq, int64_t stamp) noexcept override {
        state_->submitted[index_] = stamp;
        state_->applied[index_] = seq;
    }
};
class DualArmStreamingGroup final : public stream::CommandInput {
    const std::shared_ptr<PairState> state_;
    const std::shared_ptr<stream::Session> right_;
  public:
    DualArmStreamingGroup(std::shared_ptr<PairState> state, std::shared_ptr<stream::Session> right)
        : state_(std::move(state)), right_(std::move(right)) {}
    static nlohmann::json Start(stream::Channel& left, stream::Channel& right, int port,
                                const std::string& request);
    void receive(stream::Session& left, stream::wire::Decoder& d) override;
    void describe(nlohmann::json& status) const override;
};
}  // namespace rocos::dualarm
