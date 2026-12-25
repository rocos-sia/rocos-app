#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"
#include "../src/streaming/online_target_generator.hpp"
#include "../src/streaming/streaming_session.hpp"
#include "../src/streaming/wire.hpp"
#include <thread>
#include <random>

using namespace rocos::stream;

namespace {
Limits limits(unsigned n = 7, double dt = .001, double j = 150) {
    Limits l;
    l.dof = n;
    l.dt = dt;
    l.lo.fill(-2);
    l.hi.fill(2);
    l.v.fill(3);
    l.a.fill(10);
    l.j.fill(j);
    l.decel.fill(10);
    return l;
}
Target target(uint64_t seq, int64_t stamp) {
    Target t;
    t.seq = seq;
    t.sampled = stamp;
    t.dof = 7;
    t.q[0] = .15;
    return t;
}
}  // namespace

TEST_CASE("Discrete Ruckig is the only shaper, 2/6/7 joints, three cycle periods") {
    for (auto n : {2u, 6u, 7u})
        for (double dt : {.0005, .001, .002}) {
            CAPTURE(n);
            CAPTURE(dt);
            auto l = limits(n, dt);
            Generator g(l);
            REQUIRE(g.Reset({}));
            auto t = target(1, 1);
            t.dof = n;
            t.q[n - 1] = -.24;
            ruckig::Ruckig<7> otg(dt);
            ruckig::InputParameter<7> in;
            in.current_position = {};
            in.current_acceleration = {};
            in.current_velocity = {};
            in.max_velocity = l.v;
            in.max_acceleration = l.a;
            in.max_jerk = l.j;
            in.target_position = t.q;
            in.target_velocity = {};
            in.target_acceleration = {};
            in.synchronization = ruckig::Synchronization::Time;
            in.duration_discretization = ruckig::DurationDiscretization::Discrete;
            ruckig::Trajectory<7> path;
            REQUIRE(otg.calculate(in, path) == ruckig::Result::Working);
            unsigned step = 0;
            do {
                REQUIRE(g.Next(!step ? &t : nullptr));
                Point ref;
                path.at_time(std::min(++step * dt, path.get_duration()), ref.q, ref.v, ref.a);
                for (unsigned k = 0; k < n; ++k) REQUIRE(std::abs(g.candidate().q[k] - ref.q[k]) <= 1e-9);
                g.Commit();
                REQUIRE(step < 3000);
            } while (!g.ended());
            CHECK(g.stationary());
            CHECK(std::abs(step * dt - path.get_duration()) < 1e-10);
        }
}

TEST_CASE("Terminal velocity leads to bounded braking, latest commit survives bad target") {
    Generator g(limits());
    REQUIRE(g.Reset({}));
    Target t = target(1, 1);
    t.has_dq = true;
    t.dq[0] = .15;
    REQUIRE(g.Next(&t));
    CHECK(g.current().q[0] == 0);
    g.Commit();
    for (int k = 0; k < 2000 && !g.ended(); ++k) {
        REQUIRE(g.Next(nullptr));
        g.Commit();
    }
    REQUIRE(g.ended());
    CHECK(std::abs(g.current().v[0] - .15) < 1e-9);
    auto q = g.current().q;
    t.q[0] = 2;
    CHECK_FALSE(g.Next(&t));
    CHECK(g.current().q == q);
    for (int k = 0; k < 2000; ++k) {
        REQUIRE(g.Brake());
        g.Commit();
    }
    CHECK(g.stationary());
    CHECK(g.current().q[0] > .15);
    CHECK(g.current().q[0] < .2);
    auto l = limits();
    l.dt = 0;
    CHECK_FALSE(l.valid());
    l = limits();
    l.j[0] = NAN;
    CHECK_FALSE(l.valid());
    l = limits();
    l.a[2] = -1;
    CHECK_FALSE(l.valid());
    t.q[0] = INFINITY;
    CHECK_FALSE(limits().accepts(t));
    t.q[0] = 0;
    t.dof = 8;
    CHECK_FALSE(limits().accepts(t));
    t.dof = 7;
    t.dq[0] = NAN;
    CHECK_FALSE(limits().accepts(t));
}

TEST_CASE("100000 virtual cycles per seed with frequent reversals and end-brake restarts") {
    for (auto seed : {42u, 20261224u, 8675309u}) {
        CAPTURE(seed);
        std::mt19937 rng(seed);
        Generator g(limits(7, .001, seed == 42 ? 10000 : 150));
        REQUIRE(g.Reset({}));
        int next = 0;
        bool brake = false;
        for (int k = 0; k < 100000; ++k) {
            CAPTURE(k);
            auto t = target(k + 1, k + 1);
            t.q[0] = .022 * std::sin(.0023 * k);
            t.has_dq = rng() % 2;
            if (t.has_dq) t.dq[0] = .0506 * std::cos(.0023 * k);
            if (k == next) {
                constexpr int cadence[] = {1, 7, 20, 50, 100};
                next += cadence[rng() % 5];
                REQUIRE(g.Next(&t));
                brake = false;
            } else if (brake || g.ended()) {
                REQUIRE(g.Brake());
                brake = true;
            } else
                REQUIRE(g.Next(nullptr));
            REQUIRE(std::abs(g.candidate().a[0] - g.current().a[0]) <= (seed == 42 ? 10. : .15) + 1e-8);
            g.Commit();
        }
    }
}

TEST_CASE("Sample deadlines, sequence rejection, velocity omission and first timeout") {
    Session s(1, Config{}, limits(), 0);
    CHECK(s.check(999999999) == Reason::None);
    CHECK(s.check(1000000000) == Reason::FirstTimeout);
    CHECK_FALSE(s.Submit(target(1, 1000000001), 1000000001));
    Session x(2, Config{}, limits(), 0);
    for (int i = 1; i <= 100; ++i) {
        auto t = target(i, i);
        t.dq.fill(NAN);
        CHECK(x.Submit(t, i));
        CHECK_FALSE(x.Submit(t, i));
    }
    Target t;
    REQUIRE(x.take(t));
    CHECK(t.seq == 100);
    CHECK(t.dq == Joints{});
    CHECK(x.covered.load() == 99);
    CHECK_FALSE(x.take(t));
    CHECK_FALSE(x.Submit(target(101, 101), 100));
    CHECK_FALSE(x.Submit(target(101, 99), 110));
    CHECK_FALSE(x.Submit(target(101, 250000100), 250000100));
    CHECK(x.check(250000100) == Reason::Expired);
    Session lease(3, Config{}, limits(), 0);
    lease.lease = 55;
    CHECK(lease.check(55) == Reason::Lease);
}

TEST_CASE("An external gate controls release and cancellation without bypassing validation") {
    struct Gate : CommitGate {
        uint64_t seq = 0;
        bool stopped = false;
        bool released(uint64_t n) const noexcept override { return !stopped && seq == n; }
        bool cancelled(int64_t) const noexcept override { return stopped; }
        void cancel() noexcept override { stopped = true; }
        void applied(uint64_t, int64_t) noexcept override {}
    };
    auto gate = std::make_shared<Gate>();
    Session s(1, Config{}, limits(), 0, gate);
    auto t = target(1, 1);
    CHECK_FALSE(s.Submit(t, 1));
    REQUIRE(s.valid(t, 1));
    s.publish(t);
    CHECK_FALSE(s.take(t));
    gate->seq = 1;
    CHECK(s.take(t));
    CHECK_FALSE(s.take(t));
    s.stop(Reason::Stop);
    CHECK(gate->stopped);
    CHECK(s.check(2) == Reason::Stop);
    CHECK_FALSE(s.valid(target(2, 2), 2));
}

TEST_CASE("Latest SPSC never tears joint arrays under heavy overwrites") {
    Latest<Target> slot;
    std::thread producer([&] {
        for (int k = 1; k <= 250000; ++k) {
            auto t = target(k, k);
            t.q.fill(k);
            t.dq.fill(-k);
            slot.publish(t);
        }
    });
    uint64_t last = 0;
    bool ok = true;
    while (last < 250000) {
        Target t;
        if (!slot.take(t)) continue;
        ok &= t.seq > last;
        for (unsigned i = 0; i < 7; ++i) ok &= t.q[i] == double(t.seq) && t.dq[i] == -double(t.seq);
        last = t.seq;
    }
    producer.join();
    CHECK(ok);
}

TEST_CASE("Wire big endian vectors, lengths, schema, malformed flags and non-finite input") {
    wire::Encoder e(wire::Single, 1, 2);
    Target t;
    t.dof = 1;
    t.q[0] = 1.;
    e.target(t);
    std::string bytes = e.finish();
    const unsigned char expected[] = {0x52, 0x43, 0x53, 0x34, 1, 1, 0, 34, 0, 0, 0, 0,
                                      0,    0,    0,    1,    0, 0, 0, 0,  0, 0, 0, 2,
                                      1,    0,    0x3f, 0xf0, 0, 0, 0, 0,  0, 0};
    CHECK(bytes == std::string(reinterpret_cast<const char*>(expected), sizeof(expected)));
    CHECK_THROWS(wire::Decoder(bytes.data(), bytes.size() - 1));
    bytes[4] = 2;
    CHECK_THROWS(wire::Decoder(bytes.data(), bytes.size()));
    bytes[4] = 1;
    bytes[25] = 2;
    wire::Decoder d(bytes.data(), bytes.size());
    CHECK_THROWS(d.target(t));
    for (bool velocity : {true, false}) {
        Snapshot s;
        s.session = 7;
        s.target = target(2, 3);
        s.target.has_dq = velocity;
        s.feedback_valid = true;
        s.target.dq[2] = velocity ? .15 : 0;
        s.ref.a[6] = -2.4;
        s.phase = Phase::Tracking;
        s.error = -33;
        wire::Encoder enc(wire::State, 5, 7);
        enc.state(s);
        auto data = enc.finish();
        wire::Decoder decoder(data.data(), data.size());
        auto x = decoder.state();
        CHECK(x.ref.a == s.ref.a);
        CHECK(x.target.dq == s.target.dq);
        CHECK(x.feedback_valid);
        CHECK(x.error == -33);
    }
    wire::Encoder invalid(wire::Single, 1, 2);
    t = target(1, 1);
    t.q[2] = NAN;
    invalid.target(t);
    bytes = invalid.finish();
    wire::Decoder bad(bytes.data(), bytes.size());
    CHECK_THROWS(bad.target(t));
}

TEST_CASE("M13 offline per-axis reversal reaches 80 percent V/A/J within a safe range") {
    for (unsigned joint = 0; joint < 7; ++joint) {
        CAPTURE(joint);
        auto l = limits();
        l.v.fill(3 * (1 - 1e-9));
        Generator g(l);
        REQUIRE(g.Reset({}));
        double v = 0, a = 0, j = 0;
        for (double distance : {.7, -.7, 0.}) {
            auto t = target(1, 1);
            t.q = {};
            t.q[joint] = distance;
            unsigned tick = 0;
            do {
                REQUIRE(g.Next(tick ? nullptr : &t));
                auto p = g.candidate();
                v = std::max(v, std::abs(p.v[joint]));
                a = std::max(a, std::abs(p.a[joint]));
                j = std::max(j, std::abs(p.a[joint] - g.current().a[joint]) / l.dt);
                CHECK(std::abs(p.q[joint]) <= .700000001);
                g.Commit();
                REQUIRE(++tick < 1100);
            } while (!g.ended());
        }
        CHECK(v >= 2.4);
        CHECK(a >= 8.);
        CHECK(j >= 120.);
    }
}

TEST_CASE("Omitted velocity and explicit zero agree across target and braking boundaries") {
    auto motion = target(1, 1);
    motion.has_dq = true;
    motion.dq[0] = .10;
    Generator baseline(limits());
    REQUIRE(baseline.Reset({}));
    int arrival = 0;
    do {
        REQUIRE(baseline.Next(arrival ? nullptr : &motion));
        baseline.Commit();
        REQUIRE(++arrival < 1500);
    } while (!baseline.ended());

    for (int delay : {-1, 0, 1, 15, 200}) {
        CAPTURE(delay);
        Generator omitted(limits()), explicit_zero(limits());
        for (auto* g : {&omitted, &explicit_zero}) {
            REQUIRE(g->Reset({}));
            bool brake = false;
            for (int k = 0; k < arrival + delay; ++k) {
                REQUIRE((brake ? g->Brake() : g->Next(k ? nullptr : &motion)));
                g->Commit();
                if (g->ended()) brake = true;
            }
        }
        auto a = target(2, 2);
        a.q[0] = -.035;
        a.dq[0] = 1.5;  // stale storage has no effect when has_dq is false
        auto b = a;
        b.has_dq = true;
        b.dq = {};
        unsigned tick = 0;
        do {
            REQUIRE(omitted.Next(tick ? nullptr : &a));
            REQUIRE(explicit_zero.Next(tick ? nullptr : &b));
            REQUIRE(omitted.candidate().q == explicit_zero.candidate().q);
            REQUIRE(omitted.candidate().v == explicit_zero.candidate().v);
            REQUIRE(omitted.candidate().a == explicit_zero.candidate().a);
            omitted.Commit();
            explicit_zero.Commit();
            REQUIRE(++tick < 1500);
        } while (!omitted.ended());
        CHECK(omitted.stationary());
        CHECK(explicit_zero.stationary());
        CHECK(std::abs(omitted.current().q[0] - a.q[0]) < 1e-9);
    }
}

TEST_CASE("One unsafe joint rejects the complete update without consuming the last safe brake") {
    auto l = limits();
    Generator g(l);
    REQUIRE(g.Reset({}));
    auto t = target(1, 1);
    for (int k = 0; k < 100; ++k) {
        REQUIRE(g.Next(k ? nullptr : &t));
        g.Commit();
    }
    auto last = g.current();
    t.q[6] = l.hi[6];
    REQUIRE(l.accepts(t));
    t.has_dq = true;
    t.dq[6] = .15;
    CHECK_FALSE(g.Next(&t));
    t.q[6] -= .0001;
    CHECK_FALSE(g.Next(&t));
    t.q[6] = std::numeric_limits<double>::max();
    CHECK_FALSE(g.Next(&t));
    t.q[6] = l.lo[6];
    t.dq[6] = -.15;
    CHECK_FALSE(g.Next(&t));
    CHECK(g.current().q == last.q);
    CHECK(g.current().v == last.v);
    CHECK(g.current().a == last.a);
    for (int k = 0; k < 1000 && !g.stationary(); ++k) {
        REQUIRE(g.Brake());
        REQUIRE(g.candidate().q[6] == 0);
        g.Commit();
    }
    CHECK(g.stationary());
}

TEST_CASE("On-time publication extends the deadline even when the consumer wakes late") {
    Session s(1, Config{}, limits(), 0);
    REQUIRE(s.Submit(target(1, 100), 100));
    REQUIRE(s.Submit(target(2, 250000099), 250000099));
    CHECK(s.check(250000101) == Reason::None);
    Target x;
    REQUIRE(s.take(x));
    CHECK(x.seq == 2);
    CHECK(s.covered.load() == 1);
    for (int i = 3; i < 103; ++i) {
        auto late = target(i, 500000099 + i);
        CHECK_FALSE(s.Submit(late, late.sampled));
    }
    CHECK(s.check(500000200) == Reason::Expired);
    CHECK_FALSE(s.take(x));
    Session first(2, Config{}, limits(), 0);
    CHECK_FALSE(first.Submit(target(1, 1000000000), 1000000000));
    CHECK(first.check(1000000000) == Reason::FirstTimeout);
}
