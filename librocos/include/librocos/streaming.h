#pragma once
#include "streaming_types.hpp"
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace librocos {
using StreamSnapshot = rocos::stream::Snapshot;
using JointTarget = rocos::stream::Target;
struct StreamEndpoint {
    int http_port;
    std::string arm;  // empty for rocosAppMain, otherwise one resource name
};
enum class ReadStatus { Updated, Unchanged, Stale, Closed, ProtocolError };
struct Observation {
    StreamSnapshot state{};
    uint64_t instance = 0, sequence = 0;
    int64_t received_ns = 0;
};
class StreamingObserver {
  public:
    explicit StreamingObserver(StreamEndpoint, std::function<void(const Observation&)> callback = {});
    ~StreamingObserver();
    ReadStatus tryReadLatest(Observation& out);
    std::string status() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
// Local simulation draft. The caller enables the robot separately.
// One writer per object. Destruction requests a stop and releases acquired leases.
class StreamingClient {
  public:
    explicit StreamingClient(StreamEndpoint);
    virtual ~StreamingClient();
    uint64_t start();
    void sendJointTarget(const JointTarget&);
    void stop();
    bool waitStopped(std::chrono::milliseconds timeout);

  protected:
    // Extension for applications that own a composite command codec.
    struct Lease { std::string resource, token_header; };
    StreamingClient(StreamEndpoint, std::vector<Lease>, uint8_t command_type);
    void sendTargets(const JointTarget* targets, size_t count);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace librocos
