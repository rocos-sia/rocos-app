#include "transport.hpp"
#include "../robot.hpp"
#include <arpa/inet.h>
#include <openssl/rand.h>
#include <poll.h>
#include <unistd.h>

namespace rocos::stream {
using Json = nlohmann::json;
namespace {
uint64_t nonce() {
    uint64_t x = 0;
    while (!x)
        if (RAND_bytes(reinterpret_cast<unsigned char*>(&x), sizeof(x)) != 1)
            throw std::runtime_error("streaming random source unavailable");
    return x;
}
sockaddr_in local(int port) {
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return a;
}
void validatePort(int port) {
    if (port < 1024 || port > 65535) throw std::invalid_argument("invalid local UDP port");
}
}  // namespace
Channel::Channel(Robot& robot, int ttl, unsigned arm, int master)
    : robot_(robot),
      config_(robot.StreamingConfig()),
      arm_(arm),
      ttl_(ttl),
      master_(master),
      instance_(nonce()) {
    if (auto dir = std::getenv("ROCOS_STREAM_TRACE_DIR")) {
        trace_.open(std::string(dir) + "/cycles-" + std::to_string(arm_) + ".bin", std::ios::binary);
        if (!trace_) throw std::runtime_error("cannot open streaming evidence file");
    }
    auto a = local(config_.command_port);
    socklen_t len = sizeof(a);
    fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd_ < 0 || bind(fd_, reinterpret_cast<sockaddr*>(&a), len) ||
        getsockname(fd_, reinterpret_cast<sockaddr*>(&a), &len)) {
        if (fd_ >= 0) close(fd_);
        throw std::runtime_error("cannot bind local streaming UDP");
    }
    port_ = ntohs(a.sin_port);
    try {
        if (trace_.is_open()) recorder_ = std::thread(&Channel::recordLoop, this);
        thread_ = std::thread(&Channel::loop, this);
    } catch (...) {
        done_ = true;
        if (recorder_.joinable()) recorder_.join();
        close(fd_);
        throw;
    }
}
Channel::~Channel() {
    done_ = true;
    thread_.join();
    if (recorder_.joinable()) recorder_.join();
    close(fd_);
    renew(true);
}
void Channel::renew(bool revoke) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (session_ && !session_->closed) {
        auto now = Now();
        if (revoke || now >= session_->lease)
            session_->stop(Reason::Lease);
        else
            session_->lease = now + int64_t(ttl_) * 1000000000;
    }
}
Json Channel::subscribe(int port) {
    validatePort(port);
    std::lock_guard<std::mutex> guard(mutex_);
    if (readers_.size() >= size_t(config_.max_readers)) throw std::invalid_argument("reader limit");
    auto id = nonce();
    readers_[id] = {uint16_t(port), 0, Now() + 2000000000, false};
    return {{"instance", instance_},  {"reader", id}, {"port", port_},
            {"hz", config_.state_hz}, {"arm", arm_},  {"master_id", master_}};
}
Json Channel::describe() const {
    auto describe_arm = [](const Session& s, const Robot& robot) {
        const auto& l = s.limits;
        Json names = Json::array();
        for (unsigned i = 0; i < l.dof; ++i) names.push_back(robot.getJointName(i));
        return Json{{"joint_names", names},
                    {"dt", l.dt},
                    {"dof", l.dof},
                    {"lo", l.lo},
                    {"hi", l.hi},
                    {"v", l.v},
                    {"a", l.a},
                    {"j", l.j},
                    {"first_timeout_ms", s.config.first_command_timeout_ms},
                    {"timeout_ms", s.config.command_timeout_ms}};
    };
    return describe_arm(*session_, robot_);
}
Channel::Reservation::Reservation(Channel& c) : c_(c), lock_(c.mutex_) {}
Channel::Reservation::~Reservation() {
    if (pending_) {
        pending_->stop(Reason::Stop);
        c_.robot_.StopStreamingServo(pending_->id);
    }
}
bool Channel::Reservation::active(uint64_t id) const {
    return c_.session_ && c_.session_->id == id && !c_.session_->closed &&
           c_.session_->check(Now()) == Reason::None;
}
bool Channel::Reservation::retry(int port, const std::string& request, bool custom) const {
    if (!c_.session_ || request.empty() || request != c_.request_) return false;
    if (!active(c_.session_->id) || port != c_.writer_ || bool(c_.input_) != custom)
        throw std::invalid_argument("expired or conflicting request_id");
    return true;
}
std::shared_ptr<Session> Channel::Reservation::open(int port, std::string request,
                                                  std::shared_ptr<CommitGate> gate, uint64_t id) {
    // A portless reservation is fed exclusively by an external gated producer.
    if (port || !gate) validatePort(port);
    if (request.size() > 128) throw std::invalid_argument("request_id too long");
    if (pending_ || (c_.session_ && !c_.session_->closed))
        throw std::invalid_argument("streaming busy");
    if (c_.recordings_.size() >= 4) throw std::invalid_argument("trace writer backlog");
    if (!id) id = nonce();
    key_ = {nonce(), nonce()};
    writer_ = port;
    request_ = std::move(request);
    auto expiry = Now() + int64_t(c_.ttl_) * 1000000000;
    auto rc = c_.robot_.StartStreamingServo(id, expiry, pending_, std::move(gate));
    if (rc != Result::NoError)
        throw std::invalid_argument("stream start rejected " + std::to_string(int(rc)));
    if (pending_->log) c_.recordings_.push_back(pending_);
    return pending_;
}
void Channel::Reservation::commit(std::shared_ptr<CommandInput> input) noexcept {
    c_.session_ = std::move(pending_);
    c_.input_ = std::move(input);
    c_.writer_ = writer_;
    c_.key_ = key_;
    c_.request_ = std::move(request_);
}
Json Channel::Reservation::reply() const {
    return {{"version", 1}, {"instance", c_.instance_}, {"session", c_.session_->id},
            {"key", c_.key_}, {"port", c_.port_}, {"timeout_ms", c_.config_.command_timeout_ms},
            {"request_id", c_.request_}, {"limits", c_.describe()}};
}
Json Channel::start(int port, std::string request) {
    Reservation tx(*this);
    if (!tx.retry(port, request, false)) {
        tx.open(port, std::move(request));
        tx.commit();
    }
    auto response = tx.reply();
    response["paired"] = false;  // v1 response compatibility
    return response;
}
void Channel::stop(uint64_t id) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!session_ || session_->id != id) throw std::invalid_argument("unknown stream");
    if (!session_->closed) robot_.StopStreamingServo(id);
}
Json Channel::status() {
    std::lock_guard<std::mutex> guard(mutex_);
    Json j = {{"instance", instance_},
              {"arm", arm_},
              {"master_id", master_},
              {"readers", readers_.size()},
              {"state", robot_.GetStateString()},
              {"active", session_ && !session_->closed}};
    j["version"] = 1;
    j["dof"] = robot_.getJointNum();
    j["state_hz"] = config_.state_hz;
    j["valid"] = false;
    j["source"] = (session_ && !session_->closed) ? "Streaming"
                  : robot_.IsRciEnabled()         ? "RCI"
                  : j["state"] == "SERVOING"      ? "LegacyUdp"
                                                  : "None";
    if (!session_) return j;
    j["trace_drops"] = session_->log ? session_->log->drops.load() : 0;
    auto s = session_->latest();
    j.update({{"session", s.session},
              {"cycle", s.cycle},
              {"age_ns", s.stamp ? Now() - s.stamp : -1},
              {"command_age_ns", s.target.sampled ? Now() - s.target.sampled : -1},
              {"feedback_valid", s.feedback_valid},
              {"output_valid", s.output_valid},
              {"replans", s.replans},
              {"sampled_ns", s.stamp},
              {"source_us", s.source_us},
              {"submitted_ns", s.submitted},
              {"phase", int(s.phase)},
              {"reason", int(s.reason)},
              {"error", s.error},
              {"valid", s.feedback_valid && s.output_valid && Now() - s.stamp < 100000000},
              {"received", s.received},
              {"planned", s.planned},
              {"applied", s.applied},
              {"rejected", s.rejected},
              {"covered", s.covered},
              {"q_actual", s.actual},
              {"dq_actual", s.velocity},
              {"tau_actual", s.torque},
              {"q_target", s.target.q},
              {"dq_target", s.target.dq},
              {"has_dq", s.target.has_dq},
              {"q_ref", s.ref.q},
              {"dq_ref", s.ref.v},
              {"ddq_ref", s.ref.a},
              {"q_cmd", s.cmd},
              {"plan_ns", s.plan_ns}});
    if (input_) input_->describe(j);
    return j;
}
void Channel::incoming(const char* buf, size_t size, uint16_t port) {
    wire::Decoder d(buf, size);
    using wire::Decoder;
    Decoder::check(d.instance == instance_);
    if (d.type == wire::Subscribe || d.type == wire::Unsubscribe) {
        auto it = readers_.find(d.session);
        Decoder::check(!d.left && it != readers_.end() && it->second.port == port &&
                       Now() < it->second.expires);
        if (d.type == wire::Unsubscribe) {
            readers_.erase(it);
            return;
        }
        it->second.confirmed = true;
        it->second.expires = Now() + 2000000000;
        return;
    }
    Decoder::check(session_ && !session_->closed && writer_ && port == writer_ &&
                   d.session == session_->id && d.get() == key_[0] && d.get() == key_[1]);
    if (input_) return input_->receive(*session_, d);
    Decoder::check(d.type == wire::Single);
    Target t;
    t.seq = d.get();
    t.sampled = d.get();
    Decoder::check(t.sampled > 0);
    d.target(t);
    Decoder::check(!d.left);
    session_->Submit(t);
}
void Channel::broadcast(int64_t now) {
    auto s = session_ ? session_->latest() : Snapshot{};
    for (auto it = readers_.begin(); it != readers_.end();) {
        auto& r = it->second;
        if (now >= r.expires) {
            it = readers_.erase(it);
            continue;
        }
        if (r.confirmed && s.cycle && now - s.stamp < 100000000) {
            wire::Encoder e(wire::State, instance_, s.session);
            e.put(it->first);
            e.put(++r.seq);
            e.state(s);
            auto a = local(r.port);
            auto& bytes = e.finish();
            sendto(fd_, bytes.data(), bytes.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&a),
                   sizeof(a));
        }
        ++it;
    }
}
void Channel::recordLoop() {
    for (;;) {
        std::shared_ptr<Session> current;
        {
            std::lock_guard<std::mutex> guard(mutex_);
            if (!recordings_.empty())
                current = recordings_.front();
            else if (done_)
                return;
        }
        if (current) {
            // Load closed before draining so the final published cycle is included.
            const bool final = current->closed || done_;
            Snapshot s;
            while (current->log->pop(s)) {
                wire::Encoder e(wire::State, instance_, s.session);
                e.put(0);
                e.put(s.cycle);
                e.state(s);
                auto& bytes = e.finish();
                trace_.write(bytes.data(), bytes.size());
                if (!trace_) ++current->log->drops;
            }
            if (final) {
                trace_.flush();
                if (!trace_) ++current->log->drops;
                std::lock_guard<std::mutex> guard(mutex_);
                recordings_.pop_front();
                continue;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    }
}
void Channel::loop() {
    int64_t next = Now(), period = 1000000000LL / config_.state_hz;
    pollfd p{fd_, POLLIN, 0};
    while (!done_) {
        auto delta = std::max<int64_t>(0, next - Now());
        timespec timeout{delta / 1000000000, delta % 1000000000};
        ppoll(&p, 1, &timeout, nullptr);
        std::lock_guard<std::mutex> guard(mutex_);
        for (int i = 0; i < 32 && (p.revents & POLLIN); ++i) {
            sockaddr_in src{};
            socklen_t len = sizeof(src);
            char buf[wire::max_size + 1];
            auto n = recvfrom(fd_, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&src), &len);
            if (n < 0) break;
            if (src.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) continue;
            try {
                incoming(buf, n, ntohs(src.sin_port));
            } catch (const std::invalid_argument&) {
                if (session_ && ntohs(src.sin_port) == writer_) ++session_->rejected;
            }
        }
        auto now = Now();
        if (now >= next) {
            broadcast(now);
            next += ((now - next) / period + 1) * period;
        }
    }
}
}  // namespace rocos::stream
