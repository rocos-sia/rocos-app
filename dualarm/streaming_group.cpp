#include "streaming_group.hpp"
#include "dualarm_streaming.h"

namespace rocos::dualarm {
using namespace rocos::stream;

nlohmann::json DualArmStreamingGroup::Start(Channel& left, Channel& right, int port,
                                           const std::string& request) {
    if (&left == &right || port < 1024 || port > 65535)
        throw std::invalid_argument("invalid group or writer port");
    Channel::Reservation a(left), b(right);
    if (!a.retry(port, request, true)) {
        auto state = std::make_shared<PairState>();
        auto l = a.open(port, request, std::make_shared<ArmGate>(state, 0));
        // No independent command socket is authorized on this member.
        auto r = b.open(0, {}, std::make_shared<ArmGate>(state, 1), l->id);
        auto input = std::make_shared<DualArmStreamingGroup>(state, r);
        if (l->closed || r->closed || l->check(Now()) != Reason::None ||
            r->check(Now()) != Reason::None)
            throw std::invalid_argument("group expired during activation");
        b.commit(input);
        a.commit(input);
    }
    auto reply = a.reply();
    if (!b.active(reply.at("session").get<uint64_t>()))
        throw std::invalid_argument("expired group request_id");
    reply["paired"] = true;
    reply["right_limits"] = b.reply().at("limits");
    return reply;
}
void DualArmStreamingGroup::receive(Session& left, wire::Decoder& d) {
    wire::Decoder::check(d.type == librocos::dualarm::kPairCommand && &left != right_.get());
    Target a, b;
    a.seq = b.seq = d.get();
    a.sampled = b.sampled = d.get();
    wire::Decoder::check(a.sampled > 0);
    d.target(a);
    d.target(b);
    wire::Decoder::check(!d.left);
    const auto now = Now();
    if (!state_->ready() || !left.valid(a, now) || !right_->valid(b, now)) {
        ++left.rejected;
        ++right_->rejected;
        return;
    }
    left.publish(a);
    right_->publish(b);
    state_->published = a.seq;
}
void DualArmStreamingGroup::describe(nlohmann::json& data) const {
    data["group_id"] = right_->id;
    data["pair_seq"] = state_->published.load();
    data["complete_seq"] = std::min(state_->applied[0].load(), state_->applied[1].load());
    data["left_ns"] = state_->submitted[0].load();
    data["right_ns"] = state_->submitted[1].load();
}
}  // namespace rocos::dualarm
