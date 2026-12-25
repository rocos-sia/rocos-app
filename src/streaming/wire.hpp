#pragma once
#include "streaming_types.hpp"
#include <cstring>
#include <stdexcept>
#include <string>
#include <limits>

namespace rocos::stream::wire {
using Key = std::array<uint64_t, 2>;
enum Type : uint8_t { Single = 1, Subscribe = 3, State = 4, Unsubscribe = 5 };
constexpr size_t max_size = 1200;
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);

struct Encoder {
    std::string bytes;
    void put(uint64_t x, unsigned n = 8) {
        while (n) bytes.push_back(char(x >> (8 * --n)));
    }
    void values(const Joints& a, unsigned n) {
        for (unsigned i = 0; i < n; ++i) {
            uint64_t bits;
            std::memcpy(&bits, &a.at(i), 8);
            put(bits);
        }
    }
    Encoder(Type type, uint64_t instance, uint64_t session) {
        bytes.reserve(850);
        put(0x52435334, 4);
        put(1, 1);
        put(type, 1);
        put(0, 2);
        put(instance);
        put(session);
    }
    const std::string& finish() {
        bytes[6] = char(bytes.size() >> 8);
        bytes[7] = char(bytes.size());
        return bytes;
    }
    void target(const Target& t) {
        put(t.dof, 1);
        put(t.has_dq, 1);
        values(t.q, t.dof);
        if (t.has_dq) values(t.dq, t.dof);
    }
    void state(const Snapshot& s) {
        put(s.cycle);
        put(s.received);
        put(s.planned);
        put(s.applied);
        put(s.source_us);
        put(s.stamp);
        put(s.submitted);
        put(s.rejected);
        put(s.covered);
        put(s.replans);
        put(s.plan_ns);
        put(s.target.sampled);
        put(uint8_t(s.phase), 1);
        put(uint8_t(s.reason), 1);
        put(uint32_t(s.error), 4);
        put(s.feedback_valid | s.output_valid << 1, 1);
        target(s.target);
        for (auto p : {&s.actual, &s.velocity, &s.torque, &s.ref.q, &s.ref.v, &s.ref.a, &s.cmd})
            values(*p, s.target.dof);
    }
};
struct Decoder {
    const unsigned char* data;
    size_t left;
    uint64_t instance, session;
    Type type;
    static void check(bool ok) {
        if (!ok) throw std::invalid_argument("invalid streaming packet");
    }
    uint64_t get(unsigned n = 8) {
        check(left >= n && n <= 8);
        left -= n;
        uint64_t x = 0;
        while (n--) x = (x << 8) | *data++;
        return x;
    }
    Decoder(const void* p, size_t n) : data(static_cast<const unsigned char*>(p)), left(n) {
        check(n <= max_size && get(4) == 0x52435334 && get(1) == 1);
        type = Type(get(1));
        check(get(2) == n);
        instance = get();
        session = get();
    }
    void values(Joints& a, unsigned n) {
        for (unsigned i = 0; i < n; ++i) {
            auto x = get();
            std::memcpy(&a[i], &x, 8);
            check(std::isfinite(a[i]));
        }
    }
    void target(Target& t) {
        t.dof = get(1);
        auto flag = get(1);
        check(t.dof && t.dof <= axes && flag < 2);
        t.has_dq = flag;
        values(t.q, t.dof);
        if (flag)
            values(t.dq, t.dof);
        else
            t.dq = {};
    }
    Snapshot state() {
        Snapshot s;
        s.session = session;
        s.cycle = get();
        s.received = get();
        s.planned = get();
        s.applied = get();
        s.source_us = get();
        s.stamp = get();
        s.submitted = get();
        s.rejected = get();
        s.covered = get();
        s.replans = get();
        s.plan_ns = get();
        s.target.sampled = get();
        s.target.seq = s.planned;
        s.phase = Phase(get(1));
        s.reason = Reason(get(1));
        s.error = int32_t(get(4));
        auto flags = get(1);
        check(flags < 4 && s.phase <= Phase::Fault && s.reason <= Reason::Output);
        s.feedback_valid = flags & 1;
        s.output_valid = flags & 2;
        target(s.target);
        for (auto p : {&s.actual, &s.velocity, &s.torque, &s.ref.q, &s.ref.v, &s.ref.a, &s.cmd})
            values(*p, s.target.dof);
        check(!left);
        return s;
    }
};
}  // namespace rocos::stream::wire
