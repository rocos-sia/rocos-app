#include "recorder.hpp"
#include "lua_trace.hpp"
#include <exception>
#include <string_view>
#include "../log_event.hpp"
#include "../result.hpp"
#include <json.hpp>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <cmath>
#include <deque>
#include <vector>
#include <memory>
#include <mutex>
#include <thread>

namespace rocos::trace {
using Json = nlohmann::json;
using namespace std::chrono;

uint64_t nowNs() noexcept {
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

namespace {
uint64_t unixUs() noexcept {
    return duration_cast<microseconds>(system_clock::now().time_since_epoch()).count();
}

struct Transition {
    uint64_t mono_ns, unix_us, request, motion, origin, elapsed_ns;
    const char *from, *to, *event;
    int code;
    bool accepted, terminal;
};

uint64_t setting(const char* name, uint64_t fallback) {
    const char* value = std::getenv(name);
    if (!value) return fallback;
    size_t end = 0;
    auto number = std::stoull(value, &end);
    if (value[end] || number > 3600000000ULL) throw std::invalid_argument(name);
    return number;
}

// Only the writer thread touches the rolling buffer and the fault clips.
// Keep compact records capped at 64 MiB even if the master rate changes.
struct BlackBox {
    struct Frame { uint64_t stamp; std::vector<char> bytes; };
    std::deque<Frame> recent;
    size_t buffered = 0;
    uint64_t before = setting("ROCOS_TRACE_BEFORE_US", 30000000) * 1000;
    uint64_t after = setting("ROCOS_TRACE_AFTER_US", 10000000) * 1000;
    uint64_t overrun = setting("ROCOS_TRACE_OVERRUN_US", 20000) * 1000;
    uint64_t deadline = 0, clip = 0, last = 0;
    unsigned previous = 0;
    std::filesystem::path directory;
    std::ofstream index, out;
    bool failed = false;

    explicit BlackBox(const std::filesystem::path& dir) : directory(dir / "blackbox") {
        if (!std::filesystem::create_directory(directory))
            throw std::runtime_error("Black box already exists in " + dir.string());
        index.open(directory / "index.jsonl");
        if (!index) throw std::runtime_error("Cannot open black box index");
    }

    void finish(uint64_t stamp) {
        if (!clip || stamp <= deadline) return;
        out.close();
        failed |= !out;
        index << Json{{"kind","closed"}, {"clip",clip}, {"last_ns",last},
                      {"end_ns",deadline}, {"post_short",last + 2000000 < deadline}} << std::endl;
        clip = last = deadline = 0;
    }

    void trigger(uint64_t stamp, const char* reason) {
        finish(stamp);
        if (!clip) {
            clip = stamp;
            out.open(directory / (std::to_string(clip) + ".bin"), std::ios::binary);
            out.write("ROCTRL01", 8);
            for (const auto& frame : recent) {
                if (frame.stamp + before >= stamp && frame.stamp <= stamp + after) {
                    out.write(frame.bytes.data(), frame.bytes.size());
                    last = frame.stamp;
                }
            }
        }
        deadline = std::max(deadline, stamp + after);
        index << Json{{"kind","trigger"}, {"clip",clip}, {"mono_ns",stamp},
                      {"reason",reason}, {"end_ns",deadline}} << std::endl;
    }

    void append(const Cycle& sample, const char* bytes, size_t length) {
        const auto now = sample.mono_ns;
        finish(now);
        unsigned faults = sample.result < 0 ? 1U : 0U;
        if (sample.interval_ns > overrun || sample.total_ns > overrun) faults |= 2;
        for (size_t i = 0; i < sample.count; ++i) {
            const auto word = sample.joints[i].status_word;
            if (std::isfinite(word) && (static_cast<unsigned>(word) & 8)) faults |= 4;
        }
        const unsigned rising = faults & ~previous;
        previous = faults;
        if (rising & 1) trigger(now, "cycle_error");
        if (rising & 2) trigger(now, "cycle_overrun");
        if (rising & 4) trigger(now, "drive_fault");
        if (clip) {
            out.write(bytes, length);
            last = now;
        }
        recent.push_back({now, std::vector<char>(bytes, bytes + length)});
        buffered += length;
        while (!recent.empty() && (recent.front().stamp + before < now || buffered > 64*1024*1024)) {
            buffered -= recent.front().bytes.size();
            recent.pop_front();
        }
    }
};

struct Recorder {
    // FSM writers are serialized by Robot::Impl's state lock. The control loop
    // is the sole producer for cycles. Neither producer touches any stream.
    SpscQueue<Transition, 4096> transitions;
    SpscQueue<Cycle, 2048> cycles;
    std::atomic<uint64_t> dropped_events{0}, dropped_cycles{0};
    std::atomic<uint64_t> request_counter{0}, motion{0}, origin{0}, state_version{0};
    std::atomic<const char*> state{"ERROR_STATE"};
    std::atomic<bool> stopping{false};
    uint64_t sequence = 0, motion_counter = 0, event_count = 0;
    std::string run;
    std::mutex command_mutex;
    std::ofstream commands, events, data;
    std::unique_ptr<BlackBox> box;
    std::atomic<uint64_t> heartbeat_loss{0}, request_failure{0}, lua_failure{0};
    std::thread worker;

    explicit Recorder(const std::filesystem::path& dir) : run(dir.parent_path().filename()) {
        std::filesystem::create_directories(dir);
        for (auto name : {"events.jsonl", "commands.jsonl", "control.bin"}) {
            if (std::filesystem::exists(dir / name))
                throw std::runtime_error("Trace already exists in " + dir.string());
        }
        commands.open(dir / "commands.jsonl");
        events.open(dir / "events.jsonl");
        data.open(dir / "control.bin", std::ios::binary);
        data.write("ROCTRL01", 8);
        if (!commands || !events || !data) throw std::runtime_error("Cannot open trace outputs");
        box = std::make_unique<BlackBox>(dir);
        worker = std::thread([this] { drain(); });
    }

    void command(Json item) {
        item["run_id"] = run;
        item["mono_ns"] = nowNs();
        item["unix_us"] = unixUs();
        if (item["kind"] == "heartbeat_timeout") heartbeat_loss = item["mono_ns"].get<uint64_t>();
        if (item["kind"] == "lua_finished" && item["code"] != 0)
            lua_failure = item["mono_ns"].get<uint64_t>();
        if (item["kind"] == "response" && item.contains("success") && item["success"] == false)
            request_failure = item["mono_ns"].get<uint64_t>();
        std::lock_guard<std::mutex> guard(command_mutex);
        commands << item.dump(-1, ' ', false, Json::error_handler_t::replace) << std::endl;
    }

    void drain() {
        for (;;) {
            const bool closing = stopping.load();
            if (auto stamp = heartbeat_loss.exchange(0)) box->trigger(stamp, "heartbeat_timeout");
            if (auto stamp = request_failure.exchange(0)) box->trigger(stamp, "command_failure");
            if (auto stamp = lua_failure.exchange(0)) box->trigger(stamp, "lua_failure");
            Transition t;
            while (transitions.tryPop(t)) {
                if (t.accepted && std::strcmp(t.to, "ERROR_STATE") == 0)
                    box->trigger(t.mono_ns, "error_state");
                Json event{{"run_id", run}, {"mono_ns", t.mono_ns}, {"unix_us", t.unix_us},
                           {"request_id", t.request}, {"motion_id", t.motion}, {"origin_id", t.origin},
                           {"from", t.from}, {"to", t.to}, {"event", t.event}, {"code", t.code},
                           {"accepted", t.accepted}, {"terminal", t.terminal}, {"elapsed_ns", t.elapsed_ns}};
                if (t.terminal) {
                    const bool stopped = std::string_view(t.from) == "STOPPING" ||
                                         std::string_view(t.event) == "EventStopped";
                    event["outcome"] = t.code || std::string_view(t.to) == "ERROR_STATE"
                                           ? "failed" : stopped ? "stopped" : "completed";
                }
                if (t.code) event["reason"] = to_string(static_cast<Result>(t.code));
                else if (!t.accepted) event["reason"] = "event rejected in current state";
                ++event_count;
                events << event.dump() << '\n';
            }
            Cycle sample;
            // Bound each drain so continuous sampling cannot starve events.
            for (size_t i = 0; i < 2048 && cycles.tryPop(sample); ++i) {
                const auto* bytes = reinterpret_cast<const char*>(&sample);
                const size_t length = offsetof(Cycle, joints) + sample.count * sizeof(Joint);
                data.write(bytes, length);
                box->append(sample, bytes, length);
            }
            events.flush();
            data.flush();
            if (box->clip) box->out.flush();
            box->finish(closing ? UINT64_MAX : nowNs());
            if (closing) return;
            std::this_thread::sleep_for(milliseconds(10));
        }
    }

    ~Recorder() {
        stopping = true;
        worker.join();
        data.close();
        events.close();
        box->index.close();
        command({{"kind", "summary"}, {"cycles", sequence},
                 {"requests", request_counter.load()}, {"events", event_count},
                 {"dropped_cycles", dropped_cycles.load()}, {"dropped_events", dropped_events.load()},
                 {"write_error", !data || !events || !commands || box->failed || !box->index}});
    }
};

std::unique_ptr<Recorder> recorder;
thread_local uint64_t request = 0, request_start = 0, request_motion = 0;
thread_local uint64_t script_start = 0;
thread_local std::string script_id;
thread_local int lua_result = 0;
const char* shortName(const char* name) noexcept {
    const auto* colon = std::strrchr(name, ':');
    return colon ? colon + 1 : name;
}
} // namespace

Session::Session() {
    const char* dir = std::getenv("ROCOS_TRACE_DIR");
    if (dir && *dir) recorder = std::make_unique<Recorder>(dir);
}
Session::~Session() { recorder.reset(); }
uint64_t requestId() noexcept { return request; }
void setRequestId(uint64_t id) noexcept { request = id; }

void requestStarted(const std::string& method, const std::string& path) {
    request = request_motion = 0;
    if (!recorder || path.compare(0, 5, "/api/") || method == "OPTIONS" ||
        (method == "GET" && path == "/api/robot/state")) return;
    request = ++recorder->request_counter;
    request_start = nowNs();
    recorder->command({{"kind","request"}, {"request_id",request}, {"method",method}, {"path",path}});
}

void requestFinished(const std::string& path, const std::string& body,
                     int status, const std::string& response) {
    if (!request || !recorder) return;
    Json row{{"kind","response"}, {"request_id",request}, {"motion_id",request_motion},
             {"path",path}, {"http_status",status}, {"elapsed_ns", nowNs()-request_start}};
    // Keep only motion parameters. No headers, raw scripts, tokens or response payloads.
    if (path.find("/api/robot/") == 0 && !body.empty() && body.size() <= 65536) {
        auto input = Json::parse(body, nullptr, false);
        for (auto key : {"joints","pose","target","velocity","speed","acceleration","jerk",
                         "mode","frame","direction","joint","tool_name","theta","via","end",
                         "pose_start","center_frame","pose_via","pose_goal","pose_to","axis","port"}) {
            if (input.contains(key)) row["parameters"][key] = input[key];
        }
    }
    if (!response.empty() && response.front() == '{' && response.size() <= 1048576) {
        auto output = Json::parse(response, nullptr, false);
        if (path.find("/api/script/") == 0 && output.contains("data") &&
            output["data"].contains("script_id"))
            row["script_id"] = output["data"]["script_id"];
        if (output.contains("code")) row["code"] = output["code"];
        if (output.contains("success")) row["success"] = output["success"];
        if (output.contains("message") && output.contains("success") && output["success"] == false)
            row["reason"] = output["message"];
    }
    recorder->command(std::move(row));
    request = request_motion = 0;
}

void scriptStarted(const std::string& script) {
    if (!recorder) return;
    script_start = nowNs();
    script_id = script;
    recorder->command({{"kind","lua_started"}, {"request_id",request}, {"script_id",script}});
}

LuaCall::LuaCall(const char* name, int line, const Json& parameters)
    : parent_(request), start_(nowNs()), path_(std::string("lua/") + name),
      exceptions_(std::uncaught_exceptions()) {
    if (!recorder) return;
    request = ++recorder->request_counter;
    request_motion = 0;
    lua_result = 0;
    recorder->command({{"kind","request"}, {"method","LUA"}, {"path",path_},
                       {"request_id",request}, {"parent_id",parent_}, {"script_id",script_id},
                       {"line",line}, {"parameters",parameters}});
}

void luaResult(int code) noexcept {
    if (code < 0) lua_result = code;
}

LuaCall::~LuaCall() {
    if (!recorder) return;
    const auto id = request;
    request = parent_;
    const auto motion = request_motion;
    request_motion = 0;
    const bool success = std::uncaught_exceptions() == exceptions_ && lua_result >= 0;
    const int code = success ? 0 : lua_result < 0 ? lua_result : static_cast<int>(Result::IllegalParameter);
    try {
        Json row{{"kind","response"}, {"request_id",id}, {"path",path_}, {"parent_id",parent_},
                 {"motion_id",motion}, {"elapsed_ns",nowNs()-start_}, {"success",success}, {"code",code}};
        if (!success) row["reason"] = to_string(static_cast<Result>(code));
        recorder->command(std::move(row));
    } catch (...) {
        ++recorder->dropped_events;
    }
}

void scriptFinished(const char* status, int code) {
    if (recorder) recorder->command({{"kind","lua_finished"}, {"request_id",request},
                                     {"script_id",script_id}, {"elapsed_ns",nowNs()-script_start},
                                     {"status",status}, {"code",code}});
}

void heartbeat(bool lost) {
    if (recorder) recorder->command({{"kind", lost ? "heartbeat_timeout" : "heartbeat_resumed"},
                                    {"code", lost ? static_cast<int>(Result::LostHeartbeat) : 0}});
}

void StateLogger::record(const char* from, const char* to, bool accepted) noexcept {
    if (!recorder) return;
    auto& r = *recorder;
    const uint64_t now = nowNs();
    state = shortName(to);
    const std::string_view dest(state);
    if (accepted && (dest == "STARTING" || dest == "SERVOING")) {
        origin = request;
        motion = ++r.motion_counter;
        started = now;
    }
    if (accepted && request && motion) request_motion = motion;
    const bool terminal = accepted && motion && (dest == "STOPPED" || dest == "ERROR_STATE" ||
                           dest == "RCI" || dest == "DISABLING" || dest == "IDLE");
    if (!r.transitions.tryPush({now, unixUs(), request ? request : origin, motion, origin,
                                motion ? now-started : 0, shortName(from), state, shortName(event),
                                code, accepted, terminal})) ++r.dropped_events;
    // A failed plan can synchronously return to STOPPED before WaitMove().
    if (terminal && request && script_start && code) lua_result = code;
    if (terminal) motion = origin = 0;
    // FSM writers hold the state lock. Publish the three fields as one version.
    ++r.state_version;
    r.origin = origin;
    r.motion = motion;
    r.state = state;
    ++r.state_version;
}

Cycle* beginCycle() noexcept {
    if (!recorder) return nullptr;
    thread_local Cycle sample{};
    thread_local uint64_t previous = 0;
    sample.mono_ns = nowNs();
    sample.unix_us = unixUs();
    sample.sequence = ++recorder->sequence;
    // Never wait for a preempted state writer in the control thread.
    const char* state = nullptr;
    for (int attempt = 0; attempt < 3; ++attempt) {
        const auto version = recorder->state_version.load();
        if (version & 1) continue;
        sample.motion_id = recorder->motion.load();
        sample.request_id = recorder->origin.load();
        const auto* snapshot = recorder->state.load();
        if (version == recorder->state_version.load()) {
            state = snapshot;
            break;
        }
    }
    // The first sample of each new control thread has no previous interval.
    sample.interval_ns = previous ? sample.mono_ns - previous : 0;
    previous = sample.mono_ns;
    sample.plan_ns = sample.controller_ns = sample.output_ns = 0;
    sample.flags = sample.count = 0;
    sample.source_us = sample.heartbeat_ns = sample.dt_us = 0;
    if (!state) {
        sample.flags |= 8;
        sample.motion_id = sample.request_id = 0;
        state = "UNKNOWN";
    }
    std::memset(sample.state, 0, sizeof(sample.state));
    std::memcpy(sample.state, state, std::min(std::strlen(state), sizeof(sample.state)-1));
    return &sample;
}

void endCycle(Cycle& sample, int result) noexcept {
    sample.result = result;
    sample.total_ns = nowNs() - sample.mono_ns;
    if (!recorder->cycles.tryPush(sample)) ++recorder->dropped_cycles;
}
} // namespace rocos::trace
