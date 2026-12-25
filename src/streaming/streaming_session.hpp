#pragma once
#include "streaming_types.hpp"
#include <atomic>
#include <memory>
#include <mutex>

namespace rocos::stream {
// Single writer, single reader. Only the middle slot is shared. Its dirty bit
// and the slot index must move together, even when producers outrun consumers.
template <typename T>
class Latest {
    T slots_[3]{};
    unsigned write_ = 0, read_ = 1;
    std::atomic<unsigned> middle_{2};

  public:
    bool publish(const T& x) {
        slots_[write_] = x;
        auto old = middle_.exchange(write_ | 4, std::memory_order_acq_rel);
        write_ = old & 3;
        return old & 4;
    }
    bool take(T& x) {
        if (!(middle_.load(std::memory_order_acquire) & 4)) return false;
        read_ = middle_.exchange(read_, std::memory_order_acq_rel) & 3;
        x = slots_[read_];
        return true;
    }
};
// Optional application-owned release policy. Called on the control thread:
// implementations must be bounded, allocation-free, noexcept and thread-safe.
// A gate must not own its Session. A standalone session needs no gate.
struct CommitGate {
    virtual ~CommitGate() = default;
    virtual bool released(uint64_t seq) const noexcept = 0;
    virtual bool cancelled(int64_t now) const noexcept = 0;
    virtual void cancel() noexcept = 0;
    virtual void applied(uint64_t seq, int64_t stamp) noexcept = 0;
};
// Optional full-rate simulation evidence. Single producer and drain thread.
struct CycleLog {
    std::array<Snapshot, 2048> entries;
    std::atomic<uint64_t> head{0}, tail{0}, drops{0};
    void push(const Snapshot& x) {
        auto h = head.load(std::memory_order_relaxed);
        if (h - tail.load(std::memory_order_acquire) == entries.size()) {
            ++drops;
            return;
        }
        entries[h % entries.size()] = x;
        head.store(h + 1, std::memory_order_release);
    }
    bool pop(Snapshot& x) {
        auto t = tail.load(std::memory_order_relaxed);
        if (head.load(std::memory_order_acquire) == t) return false;
        x = entries[t % entries.size()];
        tail.store(t + 1, std::memory_order_release);
        return true;
    }
};
class Session {
    Latest<Target> targets_;
    Latest<Snapshot> states_;
    mutable std::mutex read_mutex_;
    Snapshot cache_{};
    int64_t last_sample_ = 0;
    std::atomic<int64_t> deadline_;
    std::atomic<Reason> exit_{Reason::None};
    Target queued_{};

  public:
    std::unique_ptr<CycleLog> log;
    const uint64_t id;
    const Config config;
    const Limits limits;
    const std::shared_ptr<CommitGate> gate;
    std::atomic<int64_t> lease{INT64_MAX};
    std::atomic<bool> closed{false};
    std::atomic<uint64_t> received{0}, rejected{0}, covered{0};
    Session(uint64_t id, const Config& c, const Limits& l, int64_t now, std::shared_ptr<CommitGate> policy = {})
        : deadline_(now + int64_t(c.first_command_timeout_ms) * 1000000),
          id(id),
          config(c),
          limits(l),
          gate(std::move(policy)) {
        cache_.session = id;
    }
    bool valid(const Target& t, int64_t now) const {
        return !closed && exit_ == Reason::None && now < lease && now < deadline_ &&
               (!gate || !gate->cancelled(now)) && t.seq > received && t.sampled > last_sample_ &&
               t.sampled > 0 && t.sampled <= now &&
               now - t.sampled < int64_t(config.command_timeout_ms) * 1000000 && limits.accepts(t);
    }
    // Producer is serialized by the transport. A gated writer must validate
    // before staging, then release the generation through its gate.
    void publish(Target t) {
        if (!t.has_dq) t.dq = {};
        for (size_t i = t.dof; i < axes; ++i) t.q[i] = t.dq[i] = 0;
        last_sample_ = t.sampled;
        deadline_ = last_sample_ + int64_t(config.command_timeout_ms) * 1000000;
        if (targets_.publish(t)) ++covered;
        received = t.seq;
    }
    bool Submit(const Target& t, int64_t now = Now()) {
        if (gate || !valid(t, now)) {
            ++rejected;
            return false;
        }
        publish(t);
        return true;
    }
    bool take(Target& t) {
        targets_.take(queued_);
        if (!queued_.seq || (gate && !gate->released(queued_.seq))) return false;
        t = queued_;
        queued_.seq = 0;
        return true;
    }
    void stop(Reason r) {
        Reason none = Reason::None;
        exit_.compare_exchange_strong(none, r);
        if (gate) gate->cancel();
    }
    Reason check(int64_t now) {
        if (now >= lease) stop(Reason::Lease);
        if (now >= deadline_) stop(received ? Reason::Expired : Reason::FirstTimeout);
        if (gate && gate->cancelled(now)) stop(Reason::Peer);
        return exit_.load();
    }
    void record(const Snapshot& x) {
        if (log) log->push(x);
        states_.publish(x);
    }
    Snapshot latest() {
        std::lock_guard<std::mutex> guard(read_mutex_);
        states_.take(cache_);
        return cache_;
    }
};
}  // namespace rocos::stream
