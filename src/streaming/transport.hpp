#pragma once
#include "streaming_session.hpp"
#include "wire.hpp"
#include "json.hpp"
#include <thread>
#include <map>
#include <fstream>
#include <deque>

namespace rocos {
class Robot;
namespace stream {
// An application may install a decoder for a custom authenticated payload.
// It runs only on the I/O thread. describe() runs under the same channel lock.
struct CommandInput {
    virtual ~CommandInput() = default;
    virtual void receive(Session&, wire::Decoder&) = 0;
    virtual void describe(nlohmann::json&) const = 0;
};
// Only HTTP and the non-real-time I/O thread touch the channel mutex.
class Channel {
    struct Reader {
        uint16_t port;
        uint64_t seq = 0;
        int64_t expires = 0;
        bool confirmed = false;
    };
    Robot& robot_;
    const Config config_;
    const unsigned arm_;
    const int ttl_, master_;
    const uint64_t instance_;
    int fd_ = -1;
    uint16_t port_ = 0, writer_ = 0;
    wire::Key key_{};
    std::string request_;
    nlohmann::json describe() const;
    std::mutex mutex_;
    std::map<uint64_t, Reader> readers_;
    std::shared_ptr<Session> session_;
    std::shared_ptr<CommandInput> input_;
    std::atomic<bool> done_{false};
    std::thread thread_;
    std::ofstream trace_;
    // File writes must not stall UDP delivery or management requests.
    std::thread recorder_;
    std::deque<std::shared_ptr<Session>> recordings_;
    void recordLoop();
    void loop();
    void incoming(const char*, size_t, uint16_t);
    void broadcast(int64_t);

  public:
    Channel(Robot&, int ttl, unsigned arm = 0, int master = -1);
    ~Channel();
    void renew(bool revoke = false);
    nlohmann::json status();
    nlohmann::json subscribe(int port);
    nlohmann::json start(int port, std::string request = {});
    // Non-RT. Acquire channels in a fixed order. Open all reservations before
    // committing any of them. Uncommitted sessions automatically brake.
    class Reservation {
        Channel& c_;
        std::unique_lock<std::mutex> lock_;
        std::shared_ptr<Session> pending_;
        wire::Key key_{};
        std::string request_;
        uint16_t writer_ = 0;
      public:
        explicit Reservation(Channel& channel);
        ~Reservation();
        bool retry(int port, const std::string& request, bool custom) const;
        bool active(uint64_t id) const;
        std::shared_ptr<Session> open(int port, std::string request,
                                      std::shared_ptr<CommitGate> gate = {}, uint64_t id = 0);
        void commit(std::shared_ptr<CommandInput> input = {}) noexcept;
        nlohmann::json reply() const;
    };
    void stop(uint64_t session);
};
}  // namespace stream
}  // namespace rocos
