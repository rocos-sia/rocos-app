#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"
#include "streaming_group.hpp"
#include "dualarm_streaming.h"

using namespace rocos::stream;
using namespace rocos::dualarm;

namespace {
Limits limits() {
    Limits l;
    l.dof = 7;
    l.dt = .001;
    l.lo.fill(-2);
    l.hi.fill(2);
    l.v.fill(3);
    l.a.fill(10);
    l.j.fill(150);
    l.decel.fill(10);
    return l;
}
struct Group {
    std::shared_ptr<PairState> state = std::make_shared<PairState>();
    std::shared_ptr<ArmGate> a = std::make_shared<ArmGate>(state, 0);
    std::shared_ptr<ArmGate> b = std::make_shared<ArmGate>(state, 1);
    Session left{1, Config{}, limits(), Now(), a};
    std::shared_ptr<Session> right = std::make_shared<Session>(1, Config{}, limits(), Now(), b);
    DualArmStreamingGroup group{state, right};

    void submit(uint64_t seq, double right_position = 0, bool truncated = false) {
        wire::Encoder enc(wire::Type(librocos::dualarm::kPairCommand), 3, 1);
        enc.put(seq);
        enc.put(Now());
        Target t;
        t.dof = 7;
        t.q[0] = .15;
        enc.target(t);
        t.q[0] = right_position;
        t.has_dq = true;
        if (!truncated) enc.target(t);
        const auto& data = enc.finish();
        wire::Decoder d(data.data(), data.size());
        group.receive(left, d);
    }
};
}

TEST_CASE("A partial or invalid second block publishes neither side") {
    Group g;
    CHECK_THROWS_AS(g.submit(1, 0, true), std::invalid_argument);
    g.submit(1, 3);
    CHECK(g.left.received == 0);
    CHECK(g.right->received == 0);
    CHECK(g.state->published == 0);
    CHECK(g.left.rejected == 1);
    CHECK(g.right->rejected == 1);
    g.submit(1, -.12);
    Target l, r;
    REQUIRE(g.left.take(l));
    REQUIRE(g.right->take(r));
    CHECK(l.seq == r.seq);
    CHECK(l.sampled == r.sampled);
    CHECK(l.q[0] == .15);
    CHECK(r.q[0] == -.12);
    CHECK_FALSE(l.has_dq);
    CHECK(r.has_dq);
    g.a->applied(1, 100);
    g.submit(2);
    CHECK(g.left.received == 1);
    CHECK(g.right->received == 1);
    g.b->applied(1, 130);
    g.submit(2);
    CHECK(g.state->published == 2);
    CHECK(g.left.received == 2);
    CHECK(g.right->received == 2);
}

TEST_CASE("Staged target stays invisible until release, either stalled member stops the group") {
    for (unsigned i : {0u, 1u}) {
        Group g;
        Target t;
        t.seq = 1;
        t.sampled = Now();
        t.dof = 7;
        g.left.publish(t);
        CHECK_FALSE(g.left.take(t));
        g.right->publish(t);
        CHECK_FALSE(g.right->take(t));
        g.state->published = 1;
        CHECK(g.left.take(t));
        CHECK(g.right->take(t));
        auto& first = i ? *g.right : g.left;
        auto& second = i ? g.left : *g.right;
        first.gate->applied(1, t.sampled);
        CHECK(first.check(t.sampled + 5000000) == Reason::None);
        CHECK(first.check(t.sampled + 5000001) == Reason::Peer);
        CHECK(second.check(t.sampled + 5000001) == Reason::Peer);
        CHECK_FALSE(g.state->ready());
    }
}

TEST_CASE("Stop cancels an unconsumed release and leaves independent sessions alone") {
    Group g;
    Session independent(2, Config{}, limits(), Now());
    g.submit(1);
    g.right->stop(Reason::Output);
    Target t;
    CHECK_FALSE(g.left.take(t));
    CHECK(g.left.check(Now()) == Reason::Peer);
    CHECK(g.right->check(Now()) == Reason::Output);
    CHECK(independent.check(Now()) == Reason::None);
}

TEST_CASE("SDK confirms only a fresh, healthy pair for the requested session and sequence") {
    librocos::dualarm::PairObservation pair;
    const auto now = Now();
    for (auto* obs : {&pair.left, &pair.right}) {
        obs->sequence = 1;
        obs->state.cycle = 1;
        obs->state.stamp = now;
        obs->state.session = 17;
        obs->state.applied = 42;
        obs->state.feedback_valid = obs->state.output_valid = true;
    }
    pair.left.instance = 11;
    pair.right.instance = 12;
    REQUIRE(pair.applied(17, 42));
    CHECK_FALSE(pair.applied(17, 0));
    CHECK_FALSE(pair.applied(18, 42));
    CHECK_FALSE(pair.valid(17, now + 100000000));
    CHECK_FALSE(pair.valid(17, now - 1));
    SUBCASE("same observer twice") { pair.right.instance = pair.left.instance; }
    SUBCASE("other session") { pair.right.state.session++; }
    SUBCASE("one side behind") { pair.left.state.applied--; }
    SUBCASE("missing feedback") { pair.left.state.feedback_valid = false; }
    SUBCASE("bad output") { pair.right.state.output_valid = false; }
    SUBCASE("error") { pair.left.state.error = 1; }
    SUBCASE("braking") { pair.right.state.phase = Phase::StopBrake; }
    SUBCASE("peer fault") { pair.right.state.reason = Reason::Peer; }
    CHECK_FALSE(pair.applied(17, 42));
}
