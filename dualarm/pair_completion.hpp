#pragma once
#include <librocos/streaming.h>
#include <rocos_robot/json.hpp>

namespace rocos::dualarm {
struct PairCompletion {
    uint64_t session = 0, published = 0, complete = 0;
    bool stopped = false, normal = false;

    bool lastApplied() const { return published && published == complete; }

    // Both HTTP and the SDK use the same terminal conditions. A watchdog
    // stop can also end in STOPPED, even after both outputs were accepted.
    PairCompletion(const nlohmann::json& a, const nlohmann::json& b) {
        const auto group = a.value("group_id", uint64_t{0});
        if (!group || group != b.value("group_id", uint64_t{0})) return;
        session = group;
        published = std::max(a.at("pair_seq").get<uint64_t>(), b.at("pair_seq").get<uint64_t>());
        complete = std::min(a.at("applied").get<uint64_t>(), b.at("applied").get<uint64_t>());
        auto finished = [group](const nlohmann::json& s) {
            return s.at("session") == group && s.at("state") == "STOPPED" && !s.at("active").get<bool>() &&
                   s.at("phase") == int(stream::Phase::Finished) && s.at("error") == 0;
        };
        stopped = finished(a) && finished(b);
        if (!stopped || !lastApplied()) return;
        const auto l = a.at("reason").get<int>(), r = b.at("reason").get<int>();
        constexpr int stop = int(stream::Reason::Stop), peer = int(stream::Reason::Peer);
        normal = (l == stop && (r == peer || r == stop)) || (r == stop && l == peer);
    }
};
}  // namespace rocos::dualarm
