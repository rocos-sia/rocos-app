#include <librocos/streaming.h>
#include "streaming/wire.hpp"
#include "httplib.h"
#include "json.hpp"
#include <arpa/inet.h>
#include <unistd.h>
#include <poll.h>
#include <atomic>
#include <thread>
#include <mutex>

namespace librocos {
using namespace rocos::stream;
using Json = nlohmann::json;
namespace {
using Headers = httplib::Headers;
Json request(const StreamEndpoint& e, const std::string& action, const Headers& headers = {},
             Json body = Json::object(), bool get = false) {
    if (e.http_port <= 0 || e.http_port > 65535 ||
        e.arm.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") != std::string::npos)
        throw std::invalid_argument("invalid streaming endpoint");
    auto path = (e.arm.empty() ? "/api" : "/api/arms/" + e.arm) + action;
    httplib::Client c("127.0.0.1", e.http_port);
    c.set_connection_timeout(0, 500000);
    c.set_read_timeout(1, 0);
    c.set_write_timeout(1, 0);
    auto r = get ? c.Get(path, headers) : c.Post(path, headers, body.dump(), "application/json");
    if (!r || r->status != 200) throw std::runtime_error(path + " unavailable");
    auto j = Json::parse(r->body);
    if (!j.at("success").get<bool>()) throw std::runtime_error(path + " " + j.value("message", "failed"));
    return j.value("data", Json::object());
}
struct Udp {
    int fd = -1, port = 0;
    Udp() {
        sockaddr_in local{};
        local.sin_family = AF_INET;
        local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t len = sizeof(local);
        fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        if (fd < 0 || bind(fd, reinterpret_cast<sockaddr*>(&local), len) ||
            getsockname(fd, reinterpret_cast<sockaddr*>(&local), &len)) {
            if (fd >= 0) close(fd);
            throw std::runtime_error("UDP bind failed");
        }
        port = ntohs(local.sin_port);
    }
    ~Udp() { close(fd); }
    void connectTo(int remote) {
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(remote);
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)))
            throw std::runtime_error("UDP connect failed");
    }
    bool send(wire::Encoder& e) {
        auto& b = e.finish();
        return ::send(fd, b.data(), b.size(), MSG_DONTWAIT) == ssize_t(b.size());
    }
};
}  // namespace
struct StreamingObserver::Impl {
    StreamEndpoint ep;
    Udp udp;
    std::mutex mutex;
    std::atomic<bool> done{false}, bad{false};
    Observation latest{};
    uint64_t consumed = 0;
    std::thread thread;
    Impl(StreamEndpoint e, std::function<void(const Observation&)> cb) : ep(e) {
        auto info = request(ep, "/robot/streaming/subscribe", {}, {{"port", udp.port}});
        auto instance = info.at("instance").get<uint64_t>(), reader = info.at("reader").get<uint64_t>();
        udp.connectTo(info.at("port"));
        thread = std::thread([this, instance, reader, cb] {
            int64_t next = 0;
            pollfd p{udp.fd, POLLIN, 0};
            wire::Encoder confirm(wire::Subscribe, instance, reader);
            while (!done) {
                if (Now() >= next) {
                    udp.send(confirm);
                    next = Now() + 500000000;
                }
                if (poll(&p, 1, 20) <= 0) continue;
                char buf[wire::max_size + 1];
                auto n = recv(udp.fd, buf, sizeof(buf), 0);
                if (n <= 0) continue;
                try {
                    Observation x;
                    x.received_ns = Now();
                    wire::Decoder d(buf, n);
                    if (d.instance != instance || d.type != wire::State || d.get() != reader) continue;
                    x.instance = d.instance;
                    x.sequence = d.get();
                    x.state = d.state();
                    {
                        std::lock_guard<std::mutex> lock(mutex);
                        if (x.sequence <= latest.sequence || x.state.stamp <= latest.state.stamp ||
                            (latest.state.session == x.state.session &&
                             x.state.cycle <= latest.state.cycle))
                            continue;
                        latest = x;
                    }
                    if (cb) cb(x);
                } catch (...) {
                    bad = true;
                    return;
                }
            }
            wire::Encoder unsubscribe(wire::Unsubscribe, instance, reader);
            udp.send(unsubscribe);
        });
    }
    ~Impl() {
        done = true;
        thread.join();
    }
};
StreamingObserver::StreamingObserver(StreamEndpoint e, std::function<void(const Observation&)> cb)
    : impl_(new Impl(e, std::move(cb))) {}
StreamingObserver::~StreamingObserver() = default;
ReadStatus StreamingObserver::tryReadLatest(Observation& out) {
    auto& x = *impl_;
    std::lock_guard<std::mutex> lock(x.mutex);
    out = x.latest;
    if (x.bad) return ReadStatus::ProtocolError;
    if (!out.sequence) return ReadStatus::Unchanged;
    if (out.state.phase >= Phase::Finished) return ReadStatus::Closed;
    if (Now() - out.state.stamp >= 100000000) return ReadStatus::Stale;
    if (x.consumed == out.sequence) return ReadStatus::Unchanged;
    x.consumed = out.sequence;
    return ReadStatus::Updated;
}
std::string StreamingObserver::status() const {
    return request(impl_->ep, "/robot/streaming/status", {}, nullptr, true).dump();
}

struct StreamingClient::Impl {
    StreamEndpoint ep;
    Udp udp;
    std::vector<std::pair<StreamEndpoint, Headers>> owners;
    Headers headers;
    uint64_t session = 0, instance = 0;
    wire::Key key{};
    std::thread heartbeat;
    std::atomic<bool> done{false}, lost{false};
    std::vector<Lease> leases;
    wire::Type type;
    Impl(StreamEndpoint e, std::vector<Lease> resources, uint8_t code)
        : ep(std::move(e)), leases(std::move(resources)), type(wire::Type(code)) {
        if (leases.empty() || (type == wire::Single && leases.size() != 1))
            throw std::invalid_argument("invalid stream resources");
    }
    void acquire(const StreamEndpoint& side, const std::string& id, const std::string& header) {
        const auto info =
            request(side, "/control/acquire", {}, {{"client_name", "streaming"}, {"client_id", id}});
        Headers h = {{"X-Rocos-Client-Id", id},
                     {"X-Rocos-Control-Token", info.at("token").get<std::string>()}};
        owners.emplace_back(side, h);
        if (owners.size() == 1) headers.emplace("X-Rocos-Client-Id", id);
        headers.emplace(header, info.at("token").get<std::string>());
    }
    void begin() {
        if (session || !owners.empty()) throw std::logic_error("already started");
        auto id = "stream-" + std::to_string(getpid()) + "-" + std::to_string(udp.port);
        for (const auto& lease : leases)
            acquire({ep.http_port, lease.resource}, id, lease.token_header);
        auto info = request(ep, "/robot/streaming/start", headers,
                            {{"port", udp.port}, {"request_id", id + "-" + std::to_string(Now())}});
        session = info.at("session");
        instance = info.at("instance");
        key = info.at("key").get<wire::Key>();
        udp.connectTo(info.at("port"));
        heartbeat = std::thread([this] {
            while (!done) {
                for (int i = 0; i < 25 && !done; ++i)
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                if (done) return;
                try {
                    for (auto& o : owners) request(o.first, "/control/heartbeat", o.second);
                } catch (...) {
                    lost = true;
                    return;
                }
            }
        });
    }
    void send(const JointTarget* targets, size_t count) {
        if (!session || lost || done || !targets || count != leases.size())
            throw std::logic_error("stream unavailable or mismatched target count");
        const auto& a = targets[0];
        wire::Encoder e(type, instance, session);
        e.put(key[0]);
        e.put(key[1]);
        e.put(a.seq);
        e.put(a.sampled);
        for (size_t i = 0; i < count; ++i) {
            if (targets[i].seq != a.seq || targets[i].sampled != a.sampled)
                throw std::logic_error("inconsistent target sequence or timestamp");
            e.target(targets[i]);
        }
        if (!udp.send(e)) throw std::runtime_error("stream send failed");
    }
    void stop() {
        done = true;
        // A heartbeat already in flight may take longer than the target TTL.
        // Request braking immediately. Join before releasing either lease.
        if (session) request(ep, "/robot/streaming/stop", headers, {{"session", session}});
    }
    void release() noexcept {
        if (!done) try {
                stop();
            } catch (...) {
            }
        if (heartbeat.joinable()) heartbeat.join();
        for (auto& o : owners) try {
                request(o.first, "/control/release", o.second);
            } catch (...) {
            }
        owners.clear();
    }
    ~Impl() { release(); }
};
StreamingClient::StreamingClient(StreamEndpoint e)
    : StreamingClient(e, {{e.arm, "X-Rocos-Control-Token"}}, wire::Single) {}
StreamingClient::StreamingClient(StreamEndpoint e, std::vector<Lease> leases, uint8_t code)
    : impl_(new Impl(std::move(e), std::move(leases), code)) {}
StreamingClient::~StreamingClient() = default;
uint64_t StreamingClient::start() {
    if (impl_->done || impl_->session) throw std::logic_error("use a new client for each session");
    try {
        impl_->begin();
        return impl_->session;
    } catch (...) {
        impl_->release();
        throw;
    }
}
void StreamingClient::sendJointTarget(const JointTarget& t) { sendTargets(&t, 1); }
void StreamingClient::sendTargets(const JointTarget* ts, size_t count) { impl_->send(ts, count); }
void StreamingClient::stop() { impl_->stop(); }
bool StreamingClient::waitStopped(std::chrono::milliseconds timeout) {
    auto end = std::chrono::steady_clock::now() + timeout;
    do {
        bool all = true;
        for (auto& o : impl_->owners) {
            auto j = request(o.first, "/robot/streaming/status", {}, nullptr, true);
            if (j.at("session") != impl_->session || j.at("state") != "STOPPED" ||
                j.at("active").get<bool>())
                all = false;
        }
        if (all) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } while (std::chrono::steady_clock::now() < end);
    return false;
}
}  // namespace librocos
