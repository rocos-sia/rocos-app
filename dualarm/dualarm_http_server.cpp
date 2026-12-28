#include "dualarm_http_server.hpp"
#include "streaming_group.hpp"
#include "pair_completion.hpp"

#include <arpa/inet.h>
#include <openssl/rand.h>

#include <array>
#include <cmath>
#include <set>
#include <stdexcept>

#include "arm_operations.hpp"
#include "robot_info_json.hpp"
#include "servo_session.hpp"
#include "servo_type.hpp"
#include "tool_package_json.hpp"

namespace rocos::dualarm {
namespace {
using Json = nlohmann::json;
std::string InstanceId() {
  std::array<unsigned char, 16> bytes{};
  if (RAND_bytes(bytes.data(), bytes.size()) != 1)
    throw std::runtime_error("Cannot create App instance identifier");
  const char* hex = "0123456789abcdef";
  std::string id;
  for (const auto byte : bytes) {
    id += hex[byte >> 4];
    id += hex[byte & 15];
  }
  return id;
}
void Reply(httplib::Response& res, bool success, int code,
           const std::string& message, const Json& data = nullptr) {
  res.set_content(Json{{"success", success},
                       {"code", code},
                       {"message", message},
                       {"data", data}}
                      .dump(),
                  "application/json");
}
void NotFound(httplib::Response& res) {
  res.status = 404;
  Reply(res, false, 1001, "Unknown dual-arm API path");
}
Json Body(const httplib::Request& req) {
  Json body =
      req.body.empty() ? Json::object() : Json::parse(req.body, nullptr, false);
  if (!body.is_object()) throw std::invalid_argument("Expected a JSON object");
  return body;
}
std::string String(const Json& body, const char* key) {
  if (!body.contains(key)) return "";
  if (!body[key].is_string() ||
      body[key].get_ref<const std::string&>().size() > 256)
    throw std::invalid_argument(std::string("Invalid ") + key);
  return body[key].get<std::string>();
}
void ReplyRci(httplib::Response& res, Result result, Json status,
              const char* message) {
  Reply(res, result == Result::NoError, static_cast<int>(result),
        result == Result::NoError ? message : to_string(result), status);
}
void StartRci(Robot& robot, const httplib::Request& req,
              httplib::Response& res) {
  std::string client_ip = req.remote_addr;
  if (client_ip == "::1") client_ip = "127.0.0.1";
  if (client_ip.rfind("::ffff:", 0) == 0) client_ip.erase(0, 7);
  in_addr address{};
  if (inet_pton(AF_INET, client_ip.c_str(), &address) != 1 ||
      address.s_addr == INADDR_ANY)
    throw std::invalid_argument("RCI UDP requires an IPv4 client");

  const auto body = Body(req);
  if (body.contains("port") &&
      (!body["port"].is_number_integer() || body["port"] <= 0 ||
       body["port"] > 65535))
    throw std::invalid_argument("Expected a UDP port from 1 to 65535");
  const auto mode = body.value("mode", std::string{"joint"});
  if (mode != "joint" && mode != "cartesian")
    throw std::invalid_argument("Expected mode joint or cartesian");
  const auto port = body.value("port", uint16_t{8081});
  std::shared_ptr<ServoSession> session;
  const auto result =
      robot.StartRciControl(session, port, mode, ntohl(address.s_addr));
  auto status = robot.GetRciStatus();
  if (result == Result::NoError) {
    status["port"] = port;
    status["session_id"] = session->Hex();
    status["protocol_version"] = SERVO_PROTOCOL_VERSION;
  }
  ReplyRci(res, result, std::move(status), "RCI control started");
}
Json Pose(const Frame& frame) {
  double x, y, z, w;
  frame.M.GetQuaternion(x, y, z, w);
  return {{"position",
           {{"x", frame.p.x()}, {"y", frame.p.y()}, {"z", frame.p.z()}}},
          {"orientation", {{"x", x}, {"y", y}, {"z", z}, {"w", w}}}};
}
Json State(Robot& robot) {
  const auto snap = robot.GetRobotStateSnapshot();
  Json joints = Json::array();
  for (const auto& j : snap.joints)
    joints.push_back({{"id", j.id},
                      {"name", j.name},
                      {"status", j.status},
                      {"position", j.position},
                      {"velocity", j.velocity},
                      {"torque", j.torque},
                      {"load_torque", j.load_torque}});
  return {{"robot_state", snap.state_string},
          {"rci", snap.rci},
          {"is_enabled", snap.is_enabled},
          {"is_running", snap.is_running},
          {"control_active", snap.control_active},
          {"motion_busy", snap.motion_busy},
          {"work_mode", snap.work_mode},
          {"timestamp", snap.timestamp},
          {"joint_states", joints},
          {"flange", Pose(snap.flange)},
          {"tcp", snap.tcp_valid ? Pose(snap.tcp) : Json(nullptr)},
          {"active_tool_frame_name", snap.active_tool_frame_name},
          {"active_tool_frame", Pose(snap.active_tool_frame)},
          {"active_tool_package",
           snap.active_tool_package
               ? toolPackageJson(*snap.active_tool_package, false)
               : Json(nullptr)},
          {"active_object_frame_name", snap.active_object_frame_name},
          {"active_object_frame", Pose(snap.active_object_frame)},
          {"hw_state",
           {{"joint_num", snap.joint_num}, {"state", snap.hardware_state}}}};
}
// Snapshots are collected independently. Never report completion from
// received sequence numbers, or merge unrelated single-arm sessions.
Json PairStatus(stream::Channel& left, stream::Channel& right) {
  auto a = left.status();
  auto b = right.status();
  const PairCompletion pair(a, b);
  const auto delta = a.contains("sampled_ns") && b.contains("sampled_ns")
      ? std::abs(a.at("sampled_ns").get<int64_t>() - b.at("sampled_ns").get<int64_t>()) : -1;
  return {{"same_group", pair.session != 0}, {"session", pair.session},
          {"pair_seq", pair.published}, {"complete_seq", pair.complete},
          {"last_pair_applied", pair.lastApplied()}, {"stopped", pair.stopped},
          {"normal_stop_confirmed", pair.normal},
          {"sample_delta_ns", delta}, {"left", std::move(a)}, {"right", std::move(b)}};
}
}  // namespace

DualArmHttpServer::DualArmHttpServer(DualArmController& controller)
    : controller_(controller), instance_id_(InstanceId()) {
  const auto& config = controller.Config();
  for (unsigned i = 0; i < 2; ++i) {
    if (controller.Arm(i).StreamingConfig().enabled) {
      streams_[i] = std::make_unique<stream::Channel>(controller.Arm(i), config.control_ttl_seconds,
                                                     i+1, config.arms[i].robot.ecat_id);
    }
  }
  if (!config.model_urdf.empty())
    model_ = std::make_unique<ModelBundle>(config.model_urdf,
                                           config.model_asset_root);
  server_.set_payload_max_length(64 * 1024);
  server_.set_read_timeout(5, 0);
  server_.set_write_timeout(5, 0);
  const auto handler = [this](const auto& req, auto& res) {
    const auto started = std::chrono::steady_clock::now();
    LogContext context;
    if (req.matches.size() == 4) {
      const std::string side = req.matches[1];
      if (side == "left" || side == "right") {
        const size_t index = side == "left" ? 0 : 1;
        context = {index == 0 ? deviceScope(0) : deviceScope(1),
                   controller_.Config().arms[index].robot.ecat_id};
      }
    }
    ScopedLogContext log_scope(context);
    const auto request_id = std::to_string(logNowMicros()) + "-" +
                            std::to_string(++request_sequence_);
    res.set_header("X-Rocos-Request-Id", request_id);
    try {
      Handle(req, res);
    } catch (const ApiError& error) {
      Reply(res, false, error.code, error.what());
    } catch (const Json::exception&) {
      Reply(res, false, 1001, "Invalid JSON field type");
    } catch (const std::invalid_argument& error) {
      Reply(res, false, 1001, error.what());
    } catch (const std::exception& error) {
      // Response details and request bodies may contain credentials; audit only
      // normalized operation names, status and result codes below.
      (void)error;
      res.status = 500;
      Reply(res, false, -3001, "Dual-arm request failed");
    }
    const auto body = Json::parse(res.body, nullptr, false);
    const int http_status = res.status < 0 ? 200 : res.status;
    const bool success =
        http_status < 400 && (!body.is_object() || body.value("success", true));
    const int code = body.is_object() ? body.value("code", 0) : 0;
    const bool heartbeat = req.matches.size() == 4 &&
                           req.matches[2] == "control" &&
                           req.matches[3] == "heartbeat";
    // Successful polling/heartbeat is intentionally not an operation event.
    if (!success || (req.method != "GET" && !heartbeat)) {
      std::string operation = req.method + " unknown";
      if (res.status != 404 && req.matches.size() == 4)
        operation = req.method + " " + req.matches[2].str() + "/" +
                    req.matches[3].str();
      const std::string outcome = success ? "accepted" : "rejected";
      LogManager::instance().submit(
          success ? LogLevel::Info
                  : (http_status >= 500 ? LogLevel::Error : LogLevel::Warn),
          "DualArm.Http", operation + " " + outcome, code, 0,
          {operation, request_id, outcome, http_status,
           std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now() - started)
               .count()});
    }
  };
  server_.Get("/api/arms", handler);
  server_.Get(R"(/api/workcell/(model|urdf|urdf/mesh))", handler);
  const std::string route =
      R"(/api/arms/([^/]+)/(robot|control|calibration)/(.+))";
  server_.Get(route, handler);
  server_.Post(route, handler);
  server_.Delete(route, handler);
  server_.set_error_handler([this](const auto&, auto& res) {
    if (!res.has_header("X-Rocos-Request-Id")) {
      ScopedLogContext context(LogContext{});
      const auto id = std::to_string(logNowMicros()) + "-" +
                      std::to_string(++request_sequence_);
      res.set_header("X-Rocos-Request-Id", id);
      LogManager::instance().submit(LogLevel::Warn, "DualArm.Http",
                                    "Unknown or invalid HTTP request rejected",
                                    1001, 0,
                                    {"unknown", id, "rejected", res.status, 0});
    }
    if (res.body.empty())
      Reply(res, false, 1001, "Unknown or invalid dual-arm HTTP request");
  });
}
DualArmHttpServer::~DualArmHttpServer() { Stop(); }
void DualArmHttpServer::Start() {
  const auto& config = controller_.Config();
  if (!server_.bind_to_port(config.http_host, config.http_port))
    throw std::runtime_error("Cannot bind dual-arm HTTP port");
  running_ = true;
  try {
    thread_ = std::thread([this] {
      server_.listen_after_bind();
      running_ = false;
    });
    server_.wait_until_ready();
  } catch (...) {
    server_.stop();
    running_ = false;
    throw;
  }
}
void DualArmHttpServer::Stop() {
  server_.stop();
  if (thread_.joinable()) thread_.join();
  running_ = false;
}
void DualArmHttpServer::Handle(const httplib::Request& req,
                               httplib::Response& res) {
  if (req.path.rfind("/api/workcell/", 0) == 0) {
    HandleModel(req, res, req.matches[1]);
    return;
  }
  if (req.path == "/api/arms") {
    Json arms = Json::array();
    for (size_t i = 0; i < 2; ++i) {
      const std::string side = i == 0 ? "left" : "right";
      const auto& config = controller_.Config().arms[i].robot;
      arms.push_back({{"arm", side},
                      {"device_id", config.id},
                      {"ecat_id", config.ecat_id},
                      {"joint_count", controller_.Arm(i).getJointNum()},
                      {"api_prefix", "/api/arms/" + side},
                      {"base_link", config.base_link},
                      {"tip_link", config.tip_link},
                      {"joint_names", [&] {
                         Json names = Json::array();
                         for (const auto& joint :
                              controller_.Arm(i).GetJointInfo())
                           names.push_back(joint.name);
                         return names;
                       }()}});
    }
    Reply(res, true, 0, "ok",
          {{"execution_mode", "independent"},
           {"instance_id", instance_id_},
           {"arms", arms},
           {"pair_api_prefix", "/api/arms/pair"},
           {"controller_version", ROCOS_DUALARM_CONTROLLER_VERSION},
           {"model_url", model_ ? Json("/api/workcell/model") : Json(nullptr)},
           {"capabilities",
            {{"jog", {"joint", "cartesian", "nullspace", "svd"}},
             {"motion", {"movej", "movej_ik", "movel", "movel_fk"}},
             {"frames", true},
             {"six_point_calibration", true},
             {"tool_package_calibration", true},
             {"tool_packages", false},
             {"rci", true},
             {"pair_state", true},
             {"command_protocol", 1},
             {"streaming", {{"left",bool(streams_[0])},{"right",bool(streams_[1])},
                            {"paired",bool(streams_[0] && streams_[1])},
                            {"hardware", streams_[0] && streams_[1] &&
                                             controller_.Config().HardwareStreaming()}}},
             {"synchronized_motion", false}}}});
    return;
  }
  const std::string side = req.matches[1], group = req.matches[2],
                    action = req.matches[3];
  if (side == "pair" && group == "robot" && req.method == "GET" &&
      (action == "state" || action == "info")) {
    Json result = {{"instance_id", instance_id_}};
    for (size_t i = 0; i < 2; ++i) {
      auto& robot = controller_.Arm(i);
      auto& member = result[i ? "right" : "left"];
      if (action == "info") {
        member = robotInfoJson(robot.GetJointInfo());
      } else {
        auto& context = controller_.Context(i);
        std::lock_guard<std::mutex> lock(context.status_mutex);
        member = State(robot);
        context.commands.Observe(member);
        member.update(context.commands.Metadata(instance_id_));
      }
    }
    Reply(res, true, 0, "ok", result);
    return;
  }
  if (group == "robot" && action.rfind("streaming/", 0) == 0) {
    const bool pair = side == "pair";
    const size_t arm = side == "right" ? 1 : 0;
    if ((!pair && side != "left" && side != "right") || !streams_[arm] || (pair && !streams_[1])) {
      NotFound(res);
      return;
    }
    auto& channel = *streams_[arm];
    if (req.method == "GET" && action == "streaming/status") {
      auto data = pair ? PairStatus(channel, *streams_[1]) : channel.status();
      Reply(res,true,0,"ok",data);
      return;
    }
    if (req.method != "POST") { NotFound(res); return; }
    const auto body = Body(req);
    if (!pair && action == "streaming/subscribe") {
      Reply(res,true,0,"ok",channel.subscribe(body.at("port").get<int>()));
      return;
    }
    std::unique_lock<std::mutex> first(controller_.Context(arm).command_mutex),second;
    if (pair) second=std::unique_lock<std::mutex>(controller_.Context(1).command_mutex);
    auto authorized = [&](size_t i, const char* header) {
      return !controller_.Context(i).lease.Authorize(req.get_header_value(header),
                                                     req.get_header_value("X-Rocos-Client-Id"));
    };
    if (!authorized(arm,"X-Rocos-Control-Token") || (pair && !authorized(1,"X-Rocos-Right-Token"))) {
      Reply(res,false,3007,"Control right required");
      return;
    }
    channel.renew();
    if (pair) streams_[1]->renew();
    if (action == "streaming/start") {
      const auto port = body.at("port").get<int>();
      const auto request = body.value("request_id", "");
      const auto data = pair ? DualArmStreamingGroup::Start(channel, *streams_[1], port, request)
                             : channel.start(port, request);
      Reply(res, true, 0, "ok", data);
    } else if (action == "streaming/stop") {
      const auto& id = body.at("session");
      if (!id.is_number_unsigned() || !id.get<uint64_t>())
        throw std::invalid_argument("expected a positive session id");
      if (pair) {
        // The pair route must never stop an independent left-arm writer.
        const auto status = PairStatus(channel, *streams_[1]);
        if (status.at("session") != id)
          throw std::invalid_argument("unknown pair session");
      }
      channel.stop(id.get<uint64_t>());
      Reply(res, true, 0, "stop requested",
            pair ? PairStatus(channel, *streams_[1]) : Json::object());
    } else NotFound(res);
    return;
  }
  const std::set<std::string> robot_get{
      "state",          "info",         "move_status", "enabled",
      "command_status", "tcp",          "tool_frames", "object_frames",
      "tool_frame",     "object_frame", "load_params", "urdf",
      "urdf/mesh",      "rci/status"};
  const std::set<std::string> robot_post{"enable",
                                         "disable",
                                         "reset",
                                         "movej",
                                         "pause",
                                         "resume",
                                         "stop",
                                         "movej_ik",
                                         "movel",
                                         "movel_fk",
                                         "jog/joint",
                                         "jog/cartesian",
                                         "jog/nullspace",
                                         "jog/svd",
                                         "jog/stop",
                                         "rci/enable",
                                         "rci/start",
                                         "rci/stop",
                                         "rci/disable",
                                         "tool_frame",
                                         "object_frame",
                                         "active_tool_frame",
                                         "active_object_frame",
                                         "frames/load",
                                         "frames/save",
                                         "load_params",
                                         "load_params/save"};
  const std::set<std::string> robot_delete{"tool_frame", "object_frame"};
  const std::set<std::string> control_post{"acquire", "release", "heartbeat"};
  const bool known =
      group == "calibration"
          ? ((req.method == "GET" && action == "result") ||
             (req.method == "POST" &&
              (action == "pose" || action == "run" || action == "save")))
      : group == "robot"
          ? (req.method == "GET"    ? robot_get.count(action)
             : req.method == "POST" ? robot_post.count(action)
                                    : robot_delete.count(action))
          : (req.method == "GET"
                 ? action == "status"
                 : req.method == "POST" && control_post.count(action));
  if (!known) {
    NotFound(res);
    return;
  }
  if (side != "left" && side != "right") {
    Reply(res, false, 1001, "arm must be left or right");
    return;
  }
  const size_t index = side == "left" ? 0 : 1;
  auto& robot = controller_.Arm(index);
  auto& context = controller_.Context(index);
  if (group == "robot" && req.method == "GET" && action == "command_status") {
    std::lock_guard<std::mutex> command_lock(context.command_mutex);
    const auto owner = req.get_header_value("X-Rocos-Control-Token");
    const auto auth = context.lease.Authorize(
        owner, req.get_header_value("X-Rocos-Client-Id"));
    if (auth) {
      Reply(res, false, auth,
            "Invalid or missing control credentials for selected arm");
      return;
    }
    std::lock_guard<std::mutex> status_lock(context.status_mutex);
    context.commands.Observe(State(robot));
    auto data = context.commands.Metadata(instance_id_);
    data["command"] =
        context.commands.Read(req.get_param_value("command_id"), owner);
    Reply(res, true, 0, "ok", data);
    return;
  }
  if (group == "robot" && req.method == "GET") {
    if (action == "urdf" || action == "urdf/mesh") {
      HandleModel(req, res, action);
      return;
    }
    if (action == "rci/status") {
      Reply(res, true, 0, "ok", robot.GetRciStatus());
    } else if (action == "state") {
      // Serialize publication with acceptance/stop metadata, independently of
      // slow arm command dispatch. A planning record cannot finish on idle
      // data.
      std::lock_guard<std::mutex> lock(context.status_mutex);
      auto data = State(robot);
      context.commands.Observe(data);
      data.update(context.commands.Metadata(instance_id_));
      Reply(res, true, 0, "ok", data);
    } else if (action == "info")
      Reply(res, true, 0, "ok", robotInfoJson(robot.GetJointInfo()));
    else if (action == "move_status") {
      const auto snap = robot.GetRobotStateSnapshot();
      Json data{{"robot_state", snap.state_string},
                {"is_running", snap.is_running},
                {"control_active", snap.control_active}};
      if (!req.get_param_value("task_id").empty()) {
        data["task_id"] = req.get_param_value("task_id");
        data["task"] = nullptr;  // MoveJ does not create async task IDs in the
                                 // single-arm API.
      }
      Reply(res, true, 0, "ok", data);
    } else {
      std::lock_guard<std::mutex> lock(context.command_mutex);
      Reply(res, true, 0, "ok", ReadFrames(robot, action, req));
    }
    return;
  }
  // Lease mutation and command acceptance share one arm-local lock. Another arm
  // remains independently dispatchable even during a slow enable/disable call.
  std::lock_guard<std::mutex> lock(context.command_mutex);
  if (group == "calibration" && req.method == "GET") {
    Reply(res, true, 0, "ok",
          context.calibration.Read(req.get_param_value("session_id")));
    return;
  }
  if (group == "control" && action == "status") {
    auto data = context.lease.Status();
    std::lock_guard<std::mutex> status_lock(context.status_mutex);
    data.update(context.commands.Metadata(instance_id_));
    Reply(res, true, 0, "ok", data);
    return;
  }
  if (group == "control" && action == "acquire") {
    const auto body = Body(req);
    if (body.contains("command_protocol") &&
        !body["command_protocol"].is_number_integer())
      throw std::invalid_argument("command_protocol must be an integer");
    auto client = req.get_header_value("X-Rocos-Client-Id");
    if (client.empty()) client = String(body, "client_id");
    if (client.size() > 256) throw std::invalid_argument("Invalid client_id");
    Json data;
    const bool acquired = context.lease.Acquire(
        client, String(body, "client_name"), req.remote_addr, req.remote_port,
        req.get_header_value("User-Agent"), data, ControlLease::Clock::now(),
        body.value("command_protocol", 0));
    {
      std::lock_guard<std::mutex> status_lock(context.status_mutex);
      data.update(context.commands.Metadata(instance_id_));
    }
    Reply(res, acquired, acquired ? 0 : 3008,
          acquired ? "control acquired"
                   : "control already held by another client",
          data);
    return;
  }
  // Following the RCI contract, the current arm must opt in before a client
  // can start a UDP session. A monitor can stop that session without a lease.
  if (group == "robot" && action == "rci/start") {
    StartRci(robot, req, res);
    return;
  }
  if (group == "robot" && action == "rci/stop") {
    const auto result = robot.StopRciControl();
    ReplyRci(res, result, robot.GetRciStatus(), "RCI stop requested");
    return;
  }
  const int auth =
      context.lease.Authorize(req.get_header_value("X-Rocos-Control-Token"),
                              req.get_header_value("X-Rocos-Client-Id"));
  if (auth) {
    Reply(res, false, auth,
          "Invalid or missing control credentials for selected arm");
    return;
  }
  if (streams_[index]) streams_[index]->renew(group == "control" && action == "release");
  if (group == "robot" && action == "rci/enable") {
    const auto result = robot.EnableRci();
    ReplyRci(res, result, robot.GetRciStatus(), "RCI enabled");
    return;
  }
  if (group == "robot" && action == "rci/disable") {
    const auto result = robot.DisableRci();
    ReplyRci(res, result, robot.GetRciStatus(), "RCI disable requested");
    return;
  }
  if (group == "control") {
    if (action == "heartbeat") {
      const auto body = Body(req);
      if (body.contains("command_protocol")) {
        if (!body["command_protocol"].is_number_integer() ||
            body["command_protocol"] != 1)
          throw std::invalid_argument(
              "Heartbeat can only upgrade command_protocol to 1");
        context.lease.EnableCommandProtocol();
      }
    }
    if (action == "release") context.lease.Release();
    auto data = context.lease.Status();
    std::lock_guard<std::mutex> status_lock(context.status_mutex);
    data.update(context.commands.Metadata(instance_id_));
    Reply(res, true, 0, "ok", data);
    return;
  }
  if (group == "calibration") {
    const auto state = robot.GetStateString();
    if (robot.IsRciEnabled() || (state != "IDLE" && state != "STOPPED"))
      throw ApiError(4005, "Stop the selected arm before calibration writes");
    const auto body = Body(req);
    const auto owner = req.get_header_value("X-Rocos-Control-Token");
    const auto lookup = [&](const std::string& name) {
      return robot.GetToolPackage(name);
    };
    Json data;
    if (action == "pose") {
      data = context.calibration.CapturePoint(
          body, owner,
          [&](auto& sample) {
            return robot.CaptureCalibrationPose(sample.flange, sample.joints,
                                                sample.timestamp);
          },
          lookup);
    } else if (action == "run") {
      try {
        data = context.calibration.Calculate(body, owner, lookup);
      } catch (const ApiError& error) {
        if (error.code != 4002) throw;
        Reply(
            res, false, error.code, error.what(),
            context.calibration.Read(body.at("session_id").get<std::string>()));
        return;
      }
    } else {
      context.calibration.Save(
          body, owner,
          [&](const auto& name, const auto& solution, const auto& digest,
              uint64_t revision, uint64_t& saved_revision) {
            return robot.SaveToolCalibration(name, solution, digest, revision,
                                             saved_revision);
          },
          lookup);
    }
    Reply(
        res, true, 0,
        action == "save" ? "Calibration saved; activate tool explicitly" : "ok",
        data);
    return;
  }
  const std::set<std::string> configuration{
      "tool_frame",  "object_frame", "active_tool_frame", "active_object_frame",
      "frames/load", "frames/save",  "load_params",       "load_params/save"};
  if (configuration.count(action)) {
    const auto data = WriteFrames(robot, action, req, Body(req));
    if (action == "frames/load") context.calibration.Clear();
    Reply(res, true, 0, "ok", data);
    return;
  }
  Result result = Result::NoError;
  const auto body = Body(req);
  const bool precise = action == "movej" || action == "movej_ik" ||
                       action == "movel" || action == "movel_fk";
  const bool stop = action == "stop" || action == "jog/stop";
  if (!stop && (precise || action.rfind("jog/", 0) == 0) &&
      robot.IsRciEnabled())
    throw ApiError(static_cast<int>(Result::ConflictTaskRunning),
                   "RCI owns the selected arm's motion interface");
  std::string command_id;
  if (stop) {
    if ((context.lease.CommandProtocol() == 1 ||
         body.contains("instance_id")) &&
        body.value("instance_id", std::string()) != instance_id_)
      throw ApiError(4105, "Stop requires the current App instance_id");
    // Invalidate queued and delayed old requests even when the arm is idle.
    std::lock_guard<std::mutex> status_lock(context.status_mutex);
    context.commands.Stop();
  } else if (precise || action.rfind("jog/", 0) == 0) {
    std::lock_guard<std::mutex> status_lock(context.status_mutex);
    const bool guarded = context.commands.Validate(
        body, instance_id_, context.lease.CommandProtocol() == 1, precise);
    if (guarded && precise) {
      command_id = body.at("command_id").get<std::string>();
      if (!context.commands.Begin(
              body, action, req.get_header_value("X-Rocos-Control-Token"))) {
        const auto previous = context.commands.Read(
            command_id, req.get_header_value("X-Rocos-Control-Token"));
        auto data = context.commands.Metadata(instance_id_);
        data["command"] = previous;
        Reply(res, previous.at("success"), previous.at("code"),
              previous.at("message"), data);
        return;
      }
    }
  }
  const auto finish = [&](bool success, int code, const std::string& message) {
    if (command_id.empty()) return;
    std::lock_guard<std::mutex> status_lock(context.status_mutex);
    context.commands.Finish(command_id, success, code, message);
  };
  try {
    if (stop) {
      // An idle stop is a successful cancellation fence, not an unsupported FSM
      // transition. It also covers precise requests that have not arrived yet.
      result = robot.IsMotionBusy() ? robot.StopMotion() : Result::NoError;
    } else if (precise || action.rfind("jog/", 0) == 0) {
      result = ExecuteMotion(robot, action, body);
    } else if (action == "enable")
      result = robot.SetEnabled();
    else if (action == "disable")
      result = robot.SetDisabled();
    else if (action == "reset")
      result = robot.ResetFault();
    else if (action == "pause")
      result = robot.PauseMotion();
    else if (action == "resume")
      result = robot.ResumeMotion();
  } catch (const ApiError& error) {
    finish(false, error.code, error.what());
    throw;
  } catch (const Json::exception&) {
    finish(false, 1001, "Invalid JSON field type");
    throw;
  } catch (const std::invalid_argument& error) {
    finish(false, 1001, error.what());
    throw;
  } catch (...) {
    finish(false, -3001, "Dual-arm request failed");
    throw;
  }
  const bool success =
      result == Result::NoError || result == Result::PlanFinished;
  finish(success, static_cast<int>(result),
         success ? action + " accepted" : action + " failed");
  Json data{{"robot_state", robot.GetStateString()}};
  if (action == "enable" || action == "disable" || action == "reset")
    data["enabled"] = robot.IsEnabled();
  else
    data["control_active"] = robot.IsControlActive();
  {
    std::lock_guard<std::mutex> status_lock(context.status_mutex);
    data.update(context.commands.Metadata(instance_id_));
  }
  Reply(res, success, static_cast<int>(result),
        success ? action + " accepted" : action + " failed", data);
}
void DualArmHttpServer::HandleModel(const httplib::Request& req,
                                    httplib::Response& res,
                                    const std::string& action) {
  if (!model_) {
    res.status = 404;
    Reply(res, false, -3001, "No workcell model configured");
    return;
  }
  if (action == "model") {
    auto data = model_->Manifest();
    data["urdf_url"] = "/api/workcell/urdf";
    data["mesh_url"] = "/api/workcell/urdf/mesh";
    data["arms"] = Json::array();
    for (size_t i = 0; i < 2; ++i) {
      const auto& config = controller_.Config().arms[i].robot;
      Json joints = Json::array();
      for (const auto& joint : controller_.Arm(i).GetJointInfo())
        joints.push_back(joint.name);
      data["arms"].push_back({{"arm", i == 0 ? "left" : "right"},
                              {"base_link", config.base_link},
                              {"tip_link", config.tip_link},
                              {"joint_names", joints}});
    }
    Reply(res, true, 0, "ok", data);
    return;
  }
  const std::string* bytes = &model_->Xml();
  if (action == "urdf/mesh") {
    try {
      bytes = &model_->Asset(req.get_param_value("path"));
    } catch (const std::invalid_argument& error) {
      res.status = 404;
      Reply(res, false, 1001, error.what());
      return;
    }
  }
  const auto etag = "\"" + model_->Revision() + "\"";
  res.set_header("ETag", etag);
  res.set_header("Cache-Control", "no-cache");
  if (req.get_header_value("If-None-Match") == etag) {
    res.status = 304;
    return;
  }
  res.set_content(*bytes,
                  action == "urdf" ? "text/xml" : "application/octet-stream");
}
}  // namespace rocos::dualarm
