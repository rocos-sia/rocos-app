//
// Created by think on 6/30/26.
//

#include "hardware.hpp"
#ifdef ROCOS_ENABLE_TRACE
#include "trace/recorder.hpp"
#endif

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cerrno>
#include <ctime>
#include <cmath>
#include <cctype>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "ecat_type.hpp"
#include "logger.hpp"

namespace rocos {

// ==========================================================================
// 辅助函数：YAML 字段安全读取
// ==========================================================================

/// @brief 安全读取 YAML 节点的 string 字段，不存在时返回默认值
static std::string yamlGetStr(const YAML::Node& node,
                              const std::string& key,
                              const std::string& default_val = "") {
    if (node[key]) {
        return node[key].as<std::string>();
    }
    return default_val;
}

/// @brief 安全读取 YAML 节点的 double 字段
static double yamlGetDouble(const YAML::Node& node,
                            const std::string& key,
                            double default_val = 0.0) {
    if (node[key]) {
        return node[key].as<double>();
    }
    return default_val;
}

/// @brief 安全读取 YAML 节点的 int 字段
static int yamlGetInt(const YAML::Node& node,
                      const std::string& key,
                      int default_val = 0) {
    if (node[key]) {
        return node[key].as<int>();
    }
    return default_val;
}

static std::string formatDriveIdList(const std::vector<int32_t>& ids) {
    std::ostringstream oss;
    for (size_t i = 0; i < ids.size(); ++i) {
        if (i > 0) oss << ", ";
        oss << ids[i];
    }
    return oss.str();
}

// 编码器静止噪声实测峰峰值为 3 counts；仅允许有界量化波动。
// 统一用于 Reset、使能预置和 CST→CSP 接管。额外限制关节单位偏差，避免低分辨率编码器
// 将 4 counts 放大成过大的物理位置差。始终相对于同一个预置目标，不逐帧移动基线。
static constexpr int64_t kCspHoldMaxCounts=4;
static constexpr double kCspHoldMaxPositionError=0.0002;
static constexpr double kCspHoldMaxSpeed=0.02;

static int64_t cspHoldPositionTolerance(const Drive& drive) {
    const double counts_per_unit=std::abs(drive.transform.pos_per_unit*drive.transform.ratio);
    if (!std::isfinite(counts_per_unit) || counts_per_unit<=0.0) return 0;
    return static_cast<int64_t>(std::min<double>(kCspHoldMaxCounts,
                                      std::floor(kCspHoldMaxPositionError*counts_per_unit)));
}

static double cspHoldVelocityTolerance(const Drive& drive) {
    return std::min(kCspHoldMaxSpeed,drive.limit.vel);
}

// ==========================================================================
// 静态解析函数
// ==========================================================================

Drive Hardware::parseDrive(const YAML::Node& node) {
    Drive d;
    d.id = node["id"].as<int>();
    d.joint_name = yamlGetStr(node, "joint_name", "joint_" + std::to_string(d.id));
    if (node["velocity_feedforward"])
        d.velocity_feedforward = node["velocity_feedforward"].as<bool>();

    // 解析关节力矩传感器数据来源
    std::string src = yamlGetStr(node, "torque_source", "load_torque");
    if (src == "secondary_position") {
        d.torque_source = TorqueSource::SecondaryPosition;
    } else {
        d.torque_source = TorqueSource::LoadTorque;
    }

    // 解析 limit 子节点
    if (node["limit"]) {
        const auto& lim = node["limit"];
        d.limit.lower  = yamlGetDouble(lim, "lower", -2.71);
        d.limit.upper  = yamlGetDouble(lim, "upper", 2.71);
        d.limit.vel    = yamlGetDouble(lim, "vel", 3.0);
        d.limit.acc    = yamlGetDouble(lim, "acc", 10.0);
        d.limit.jerk   = yamlGetDouble(lim, "jerk", 150.0);
        d.limit.deceleration = yamlGetDouble(lim, "deceleration", 0.0);
        d.limit.torque_rate = yamlGetDouble(lim, "torque_rate", 200.0);
        d.limit.following_error = yamlGetDouble(lim, "following_error", 0.0);
        if (!std::isfinite(d.limit.torque_rate) || d.limit.torque_rate <= 0 ||
            !std::isfinite(d.limit.following_error) || d.limit.following_error < 0)
            throw std::invalid_argument("Invalid torque_rate/following_error limit");
        d.limit.velocity_offset = yamlGetDouble(lim, "velocity_offset", 0.0);
        d.limit.effort = yamlGetDouble(lim, "effort", 30.0);
    }

    // 解析 transform 子节点
    if (node["transform"]) {
        const auto& trans = node["transform"];
        if (trans["cnt_per_unit"])
            throw std::invalid_argument("transform.cnt_per_unit was renamed to pos_per_unit");
        d.transform.ratio          = yamlGetDouble(trans, "ratio", 1.0);
        d.transform.offset_pos_cnt = yamlGetInt(trans, "offset_pos_cnt", 0);
        d.transform.pos_per_unit = yamlGetDouble(trans, "pos_per_unit", 1.0);
        d.transform.vel_per_unit = yamlGetDouble(trans, "vel_per_unit", d.transform.pos_per_unit);
        d.transform.load_torque_per_unit = yamlGetDouble(trans, "load_torque_per_unit", 1.0);
        d.transform.torque_per_unit = yamlGetDouble(trans, "torque_per_unit", 1.0);
        for (double scale : {d.transform.ratio, d.transform.pos_per_unit, d.transform.vel_per_unit,
                             d.transform.torque_per_unit, d.transform.load_torque_per_unit})
            if (!std::isfinite(scale) || scale == 0.0)
                throw std::invalid_argument("Hardware transform scales must be finite and nonzero");
        d.transform.user_unit_name = yamlGetStr(trans, "user_unit_name", "rad");
        const auto sensor = trans["sensor_torque"];
        if (sensor.IsDefined()) {
            if (sensor.IsMap() && sensor["mv_per_nm"].IsDefined())
                throw std::invalid_argument("transform.sensor_torque.mv_per_nm is obsolete; use nm_per_mv (N·m/mV)");
            if (!sensor.IsMap() || sensor.size() != 2 || !sensor["offset_mv"] || !sensor["nm_per_mv"])
                throw std::invalid_argument("transform.sensor_torque requires offset_mv and nm_per_mv");
            const double offset_mv = sensor["offset_mv"].as<double>();
            const double nm_per_mv = sensor["nm_per_mv"].as<double>();
            if (!std::isfinite(offset_mv) || !std::isfinite(nm_per_mv) || nm_per_mv == 0.0)
                throw std::invalid_argument("transform.sensor_torque requires finite values and nonzero nm_per_mv");
            d.transform.sensor_torque = Drive::Transform::SensorTorqueCalibration{offset_mv, nm_per_mv};
        }
    }

    // 解析 inputs 子节点（PDO 变量名映射）
    if (node["inputs"]) {
        const auto& in = node["inputs"];
        d.inputs.status_word              = yamlGetStr(in, "status_word");
        d.inputs.position_actual_value    = yamlGetStr(in, "position_actual_value");
        d.inputs.velocity_actual_value    = yamlGetStr(in, "velocity_actual_value");
        d.inputs.torque_actual_value      = yamlGetStr(in, "torque_actual_value");
        d.inputs.load_torque_value        = yamlGetStr(in, "load_torque_value");
        d.inputs.secondary_position_value = yamlGetStr(in, "secondary_position_value");
        d.inputs.digital_inputs           = yamlGetStr(in, "digital_inputs");
        d.inputs.digital_outputs          = yamlGetStr(in, "digital_outputs");
    }

    // 解析 outputs 子节点（PDO 变量名映射）
    if (node["outputs"]) {
        const auto& out = node["outputs"];
        d.outputs.control_word      = yamlGetStr(out, "control_word");
        d.outputs.mode_of_operation = yamlGetStr(out, "mode_of_operation");
        d.outputs.target_position   = yamlGetStr(out, "target_position");
        d.outputs.target_velocity   = yamlGetStr(out, "target_velocity");
        d.outputs.velocity_offset   = yamlGetStr(out, "velocity_offset");
        d.outputs.target_torque     = yamlGetStr(out, "target_torque");
        d.outputs.digital_outputs   = yamlGetStr(out, "digital_outputs");
    }

    if (d.velocity_feedforward && d.outputs.velocity_offset.empty())
        throw std::invalid_argument("velocity_feedforward requires outputs.velocity_offset: " + d.joint_name);
    return d;
}

FTSensor Hardware::parseFTSensor(const YAML::Node& node) {
    FTSensor ft;
    ft.id = node["id"].as<int>();

    // 解析 6 通道 PDO 变量名映射
    if (node["inputs"]) {
        const auto& in = node["inputs"];
        ft.inputs.fx = yamlGetStr(in, "fx");
        ft.inputs.fy = yamlGetStr(in, "fy");
        ft.inputs.fz = yamlGetStr(in, "fz");
        ft.inputs.tx = yamlGetStr(in, "tx");
        ft.inputs.ty = yamlGetStr(in, "ty");
        ft.inputs.tz = yamlGetStr(in, "tz");
    }

    // 解析标定偏置值
    if (node["offset"]) {
        const auto& off = node["offset"];
        ft.offset = Wrench(
            rocos::Vector(yamlGetDouble(off, "fx", 0.0),
                        yamlGetDouble(off, "fy", 0.0),
                        yamlGetDouble(off, "fz", 0.0)),
            rocos::Vector(yamlGetDouble(off, "tx", 0.0),
                        yamlGetDouble(off, "ty", 0.0),
                        yamlGetDouble(off, "tz", 0.0))
        );
    }

    return ft;
}

IO Hardware::parseIO(const YAML::Node& node) {
    IO io;
    io.id = node["id"].as<int>();

    // IO 通道数
    io.digital_in_channels  = yamlGetInt(node, "digital_in_channels", 0);
    io.digital_out_channels = yamlGetInt(node, "digital_out_channels", 0);
    io.analog_in_channels   = yamlGetInt(node, "analog_in_channels", 0);
    io.analog_out_channels  = yamlGetInt(node, "analog_out_channels", 0);

    // 输入 PDO 映射
    if (node["inputs"]) {
        const auto& in = node["inputs"];
        io.inputs.digital_inputs  = yamlGetStr(in, "digital_inputs");
        io.inputs.digital_outputs = yamlGetStr(in, "digital_outputs");
        io.inputs.analog_inputs   = yamlGetStr(in, "analog_inputs");
    }

    // 输出 PDO 映射
    if (node["outputs"]) {
        const auto& out = node["outputs"];
        io.outputs.digital_outputs = yamlGetStr(out, "digital_outputs");
        io.outputs.analog_outputs  = yamlGetStr(out, "analog_outputs");
    }

    return io;
}

// ==========================================================================
// 构造 / 析构
// ==========================================================================

Hardware::Hardware(const std::string& yaml_file_path, int ecat_id, uint32_t cycle_timeout_ms)
    : Hardware(loadFromYAML(yaml_file_path), ecat_id, cycle_timeout_ms) {}

Hardware::Hardware(const HardwareConfig& config, int ecat_id, uint32_t cycle_timeout_ms)
    : cycle_timeout_ms_(cycle_timeout_ms), config_(config) {
    auto log_ptr = Logger::getInstance("Hardware");

    // 2. 构建 ID → 索引 O(1) 查找表（vector 预分配 + -1 哨兵）
    buildIDLookupTables();

    // 3. 连接 EtherCAT 共享内存
    ec_ptr_ = EcatConfig::getInstance(ecat_id);
    if (ec_ptr_ == nullptr) {
        log_ptr->error("Failed to get EcatConfig instance (id={})", ecat_id);
        throw std::runtime_error("EcatConfig initialization failed");
    }

    // v2 连接已验证固定头部和 PDO 布局；等待首个周期通知。
    WaitForSignal();

    // 5. 初始化阶段：一次性解析所有 PDO 变量名 → 缓存索引
    //    运行阶段通过缓存索引读写，不再有字符串查找开销
    buildPDOCache();
    velocity_offset_counts_.resize(config_.drives.size());
    ClearVelocityOffset();

    // 6. 初始化 CiA 402 状态机（与 drive_pdo_cache_ 并行，同一索引）
    drive_sm_state_.resize(config_.drives.size());
    for (size_t i = 0; i < config_.drives.size(); ++i) {
        if (drive_pdo_cache_[i].status_word) {
            Statusword sw;
            sw.setFromRawStatusword(drive_pdo_cache_[i].status_word.read());
            drive_sm_state_[i].targetState = sw.getDriveState();
        }

        // 上使能前将目标位置同步为当前位置，防止 CSP 模式下飞车
        if (drive_pdo_cache_[i].target_position && drive_pdo_cache_[i].position_actual_value) {
            drive_pdo_cache_[i].target_position.write(drive_pdo_cache_[i].position_actual_value.read());
        }
    }

    // 7. 启动状态机后台线程
    sm_thread_running_ = true;
    sm_thread_ = std::make_unique<std::thread>(&Hardware::smWorkingThread, this);

    log_ptr->info("Hardware initialized: {} drives, {} ft_sensors, {} io modules",
                  config_.drives.size(),
                  config_.ft_sensors.size(),
                  config_.ios.size());
}

Hardware::~Hardware() {
    ScopedLogContext log_scope(log_context_);
    sm_thread_running_ = false;
    if (sm_thread_ && sm_thread_->joinable()) {
        sm_thread_->join();
    }
    try { ClearVelocityOffset(); } catch (...) {}
    // EcatConfig 是单例，不由 Hardware 管理生命周期
}

void Hardware::WaitForSignal() {
    if (cycle_timeout_ms_ > 0) {
        // 使用同一通知槽，独立实验可在断流后退出等待并请求下使能。
        auto* signal = ec_ptr_->sem_mutex[8];
        if (!signal || signal == SEM_FAILED) throw std::runtime_error("Invalid EtherCAT cycle semaphore");
        timespec deadline{};
        if (clock_gettime(CLOCK_MONOTONIC, &deadline) != 0)
            throw std::runtime_error("Cannot read cycle deadline clock");
        deadline.tv_sec += cycle_timeout_ms_ / 1000;
        deadline.tv_nsec += static_cast<long>(cycle_timeout_ms_ % 1000) * 1000000L;
        deadline.tv_sec += deadline.tv_nsec / 1000000000L;
        deadline.tv_nsec %= 1000000000L;
        while (sem_clockwait(signal, CLOCK_MONOTONIC, &deadline) != 0) {
            if (errno == EINTR) continue;
            if (errno == ETIMEDOUT) throw std::runtime_error("EtherCAT cycle timed out");
            throw std::runtime_error("EtherCAT v2 cycle wait failed");
        }
        return;
    }
    if (!ec_ptr_->waitForSignal(8)) {
        throw std::runtime_error("EtherCAT v2 cycle wait failed");
    }
}

uint32_t Hardware::GetDt() const {
    // mujoco 写 ecatBus->dt → 共享内存 → app Hardware::GetDt()
    if (ec_ptr_ == nullptr || ec_ptr_->ecatBus == nullptr) {
        return 0;
    }
    return ec_ptr_->getDt();
}

bool Hardware::Reset() {
    ClearVelocityOffset();
    return true;
}

Result Hardware::ClearFault() {
    ClearVelocityOffset();
    for (const auto& drive : config_.drives) {
        const auto idx = getDriveIdx(drive.id);
        if (idx < 0) {
            return Result::JointStateError;
        }

        if (!setDriverState(static_cast<size_t>(idx), DriveState::SwitchOnDisabled)) {
            return Result::JointStateError;
        }
    }

    safety_stop_.store(false);
    return Result::NoError;
}

Result Hardware::VerifyCspState(bool enabled, bool simulation) const {
    try {
        for (int attempt=0;attempt<3;++attempt) {
            if (safety_stop_.load() || !GetDt() || ec_ptr_->getBusCurrentState()!=8 ||
                drive_pdo_cache_.empty()) return Result::JointStateError;
            if (CheckFeedbackFreshness(uint64_t(GetDt())*20)!=Result::NoError)
                return Result::LostHeartbeat;
            const auto before=ec_ptr_->getTimestamp();
            for (size_t i=0;i<drive_pdo_cache_.size();++i) {
                const auto& c=drive_pdo_cache_[i];
                if (!c.status_word || !c.mode_of_operation || (!c.mode_display && !simulation))
                    return Result::ResourceUnavailable;
                Statusword sw; sw.setFromRawStatusword(c.status_word.read());
                const auto required=enabled ? DriveState::OperationEnabled : DriveState::SwitchOnDisabled;
                if (sw.getDriveState()!=required) return Result::JointStateError;
                if (c.mode_of_operation.read()!=8 || (c.mode_display && c.mode_display.read()!=8))
                    return Result::JointStateError;
                if (!enabled) {
                    if (!c.target_position || !c.position_actual_value || !c.velocity_actual_value)
                        return Result::ResourceUnavailable;
                    const auto& transform=config_.drives[i].transform;
                    const double dq=static_cast<double>(c.velocity_actual_value.read()) /
                                    transform.vel_per_unit / transform.ratio;
                    if (!std::isfinite(dq) || std::abs(dq)>cspHoldVelocityTolerance(config_.drives[i]) ||
                        std::abs(int64_t(c.target_position.read())-int64_t(c.position_actual_value.read()))>cspHoldPositionTolerance(config_.drives[i]) ||
                        (c.target_torque && c.target_torque.read()!=0) ||
                        (c.target_velocity && c.target_velocity.read()!=0) ||
                        (c.velocity_offset && c.velocity_offset.read()!=0))
                        return Result::JointStateError;
                }
            }
            if (before==ec_ptr_->getTimestamp()) return Result::NoError;
        }
        return Result::LostHeartbeat;
    } catch (...) {
        return Result::JointStateError;
    }
}

Result Hardware::PrepareCspHold(JntArray& hold, bool simulation) {
    return prepareCspHold(hold,simulation,false);
}

Result Hardware::PrepareEnabledCspHold(JntArray& hold) {
    return prepareCspHold(hold,false,true);
}

Result Hardware::prepareCspHold(JntArray& hold, bool simulation, bool from_cst) {
    ScopedLogContext log_scope(log_context_);
    // Robot 持有控制循环锁；复位路径为全部下使能，CST 交接路径保持使能。
    if (safety_stop_.load() || !GetDt() || ec_ptr_->getBusCurrentState()!=8 || config_.drives.empty())
        return Result::JointStateError;
    const auto n=config_.drives.size();
    std::vector<int32_t> actual_raw(n);
    std::vector<PdoEntry<int16_t>> torque_targets(n),torque_offsets(n);
    std::vector<PdoEntry<int32_t>> velocity_targets(n),velocity_offsets(n);
    const auto joint_count=ModelJointCount();
    if (!joint_count) return Result::UnmatchedJointsNumber;
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(250);
    bool mode_requested=false;
    bool position_preloaded=false;
    int failure_axis=-1;
    const char* failure_reason="unspecified";
    bool motion_violation=false;
    int64_t failure_delta=0;
    double failure_dq=0.0;
    auto reject=[&](Result rc, const char* reason, int axis=-1) {
        failure_reason=reason;
        failure_axis=axis;
        return rc;
    };
    auto fail=[&](Result rc) {
        if (from_cst && mode_requested) RequestSafetyStop();
        {
            auto log=Logger::getInstance("Hardware");
            log->error("{}: phase={}, reason={}, result={}, failed_drive={}",
                       from_cst ? "CST to CSP handoff" : "Disabled CSP hold preparation",
                       mode_requested ? "confirm_csp" : position_preloaded ? (from_cst ? "preload" : "confirm_csp") : "preflight",
                       failure_reason, static_cast<int>(rc),
                       failure_axis>=0 ? config_.drives[static_cast<size_t>(failure_axis)].joint_name : "all");
            if (motion_violation)
                log->error("CSP hold motion violation at rejection: delta_counts={}, allowed_counts={}, dq_rad_s={:.6f}, allowed_dq={:.6f}",
                           failure_delta,cspHoldPositionTolerance(config_.drives[static_cast<size_t>(failure_axis)]),
                           failure_dq,cspHoldVelocityTolerance(config_.drives[static_cast<size_t>(failure_axis)]));
            // 若已请求安全停止，下面的逐轴状态是停止请求后的快照，不再写入任何 PDO。
            for (size_t i=0;i<n;++i) {
                const auto& c=drive_pdo_cache_[i];
                if (!c.status_word || !c.mode_of_operation || !c.mode_display ||
                    !c.position_actual_value || !c.target_position || !c.velocity_actual_value) continue;
                const auto actual=c.position_actual_value.read();
                const auto target=c.target_position.read();
                log->error("CSP hold axis: joint={}, statusword=0x{:04x}, requested_mode={}, actual_mode={}, "
                           "actual_counts={}, target_counts={}, preload_counts={}, delta_counts={}, dq_rad_s={:.6f}",
                           config_.drives[i].joint_name, c.status_word.read(),
                           static_cast<int>(c.mode_of_operation.read()), static_cast<int>(c.mode_display.read()),
                           actual, target, position_preloaded ? actual_raw[i] : target,
                           int64_t(actual)-(position_preloaded ? actual_raw[i] : target),
                           GetJointVelocity(config_.drives[i].id));
            }
        }
        return rc;
    };
    auto driveState=[&]() -> Result {
        if (safety_stop_.load() || ec_ptr_->getBusCurrentState()!=8 ||
            CheckFeedbackFreshness(uint64_t(GetDt())*20)!=Result::NoError) return reject(Result::LostHeartbeat,"stale_feedback_or_bus_not_op");
        for (size_t i=0;i<drive_pdo_cache_.size();++i) {
            const auto& c=drive_pdo_cache_[i];
            if (!c.status_word || !c.control_word || !c.position_actual_value || !c.velocity_actual_value ||
                !c.target_position || !c.mode_of_operation || (!c.mode_display && !simulation))
                return reject(Result::ResourceUnavailable,"required_pdo_missing",i);
            Statusword sw; sw.setFromRawStatusword(c.status_word.read());
            const auto required=from_cst ? DriveState::OperationEnabled : DriveState::SwitchOnDisabled;
            if (sw.getDriveState()!=required) return reject(Result::JointStateError,"unexpected_statusword",i);
            if (from_cst) {
                if (!c.mode_display || !c.target_torque || !c.torque_actual_value) return reject(Result::ResourceUnavailable,"cst_pdo_missing",i);
                const auto actual_mode=c.mode_display.read();
                if (!mode_requested && (c.mode_of_operation.read()!=10 || actual_mode!=10 ||
                                        !(c.status_word.read()&(1u<<12)))) return reject(Result::JointStateError,"cst_not_confirmed",i);
                if (mode_requested && (c.mode_of_operation.read()!=8 || (actual_mode!=10 && actual_mode!=8)))
                    return reject(Result::JointStateError,"unexpected_mode_during_takeover",i);
            }
        }
        return Result::NoError;
    };
    try {
        auto rc=driveState();
        if (rc!=Result::NoError) return fail(rc);
        // 发现已映射但未显式配置的输出（旧主站可仅提供名称）。无映射表示无残留通道。
        for (size_t i=0;i<n;++i) {
            const auto& drive=config_.drives[i];
            const auto& c=drive_pdo_cache_[i];
            torque_targets[i]=c.target_torque; velocity_targets[i]=c.target_velocity;
            velocity_offsets[i]=c.velocity_offset;
            const auto& slave=ec_ptr_->ecatBus->slaves[drive.id];
            for (int j=0;j<slave.output_var_num;++j) {
                const auto& v=slave.output_vars[j];
                std::string name(v.name);
                std::transform(name.begin(),name.end(),name.begin(),
                               [](unsigned char ch){return static_cast<char>(std::tolower(ch));});
                auto matches=[&](uint16_t index,const char* fallback){
                    return (v.index==index && v.sub_index==0) || (!v.index && name==fallback);
                };
                if (matches(0x6071,"target torque")) torque_targets[i]=PdoEntry<int16_t>::output(*ec_ptr_,drive.id,v.name);
                if (matches(0x60ff,"target velocity")) velocity_targets[i]=PdoEntry<int32_t>::output(*ec_ptr_,drive.id,v.name);
                if (matches(0x60b1,"velocity offset")) velocity_offsets[i]=PdoEntry<int32_t>::output(*ec_ptr_,drive.id,v.name);
                if (matches(0x60b2,"torque offset")) torque_offsets[i]=PdoEntry<int16_t>::output(*ec_ptr_,drive.id,v.name);
            }
        }
        // 先取得同一新鲜反馈帧中的实际编码器码值，全部校验后才写输出。
        bool captured=false;
        for (int attempt=0;attempt<5&&!captured;++attempt) {
            const auto stamp=ec_ptr_->getTimestamp();
            rc=driveState(); if (rc!=Result::NoError) return fail(rc);
            for (size_t i=0;i<n;++i) {
                const auto& drive=config_.drives[i];
                const auto& c=drive_pdo_cache_[i];
                actual_raw[i]=c.position_actual_value.read();
                const double q=cntToUnit(drive,actual_raw[i]);
                if (unitToCnt(drive,q)!=actual_raw[i]) return Result::PosLimit;
                const double dq=GetJointVelocity(drive.id);
                if (!std::isfinite(dq) || std::abs(dq)>cspHoldVelocityTolerance(drive))
                    return Result::SpeedLimit;
            }
            captured=stamp==ec_ptr_->getTimestamp();
        }
        if (!captured) return Result::LostHeartbeat;
        JntArray target(joint_count);
        for (size_t i=0;i<joint_count;++i) {
            const auto idx=getDriveIdx(DriveIdByModelIndex(i));
            if (idx<0) return Result::JointStateError;
            target(i)=cntToUnit(config_.drives[idx],actual_raw[idx]);
        }
        auto coupled=target;
        rc=ApplyPositionCoupling(coupled); if (rc!=Result::NoError) return rc;
        for (size_t i=0;i<joint_count;++i) {
            const auto idx=getDriveIdx(DriveIdByModelIndex(i));
            if (unitToCnt(config_.drives[idx],coupled(i))!=actual_raw[idx])
                return Result::JointStateError; // 不允许联动约束使首次目标偏离实测编码器
        }
        rc=driveState(); if (rc!=Result::NoError) return fail(rc);
        std::vector<int16_t> held_torque(n),held_torque_offset(n);
        {
            std::lock_guard<std::mutex> lock(output_mutex_);
            if (safety_stop_.load()) return Result::LostHeartbeat;
            clearVelocityOffsetLocked();
            for (size_t i=0;i<n;++i) {
                auto& c=drive_pdo_cache_[i];
                if (torque_targets[i]) {
                    held_torque[i]=torque_targets[i].read();
                    if (!from_cst) torque_targets[i].write(0);
                }
                if (torque_offsets[i]) {
                    held_torque_offset[i]=torque_offsets[i].read();
                    if (!from_cst) torque_offsets[i].write(0);
                }
                if (velocity_targets[i]) velocity_targets[i].write(0);
                if (velocity_offsets[i]) velocity_offsets[i].write(0);
                c.target_position.write(actual_raw[i]);
            }
            if (!from_cst) {
                for (size_t i=0;i<n;++i) drive_pdo_cache_[i].mode_of_operation.write(8);
                output_snapshot_.mode=8;
                output_snapshot_.torque.resize(joint_count);
                output_snapshot_.torque.data.setZero();
            }
            output_snapshot_.position=target;
            position_preloaded=true;
        }
        auto checkPreload=[&]() -> Result {
            auto r=driveState(); if (r!=Result::NoError) return r;
            for (size_t i=0;i<n;++i) {
                const auto& c=drive_pdo_cache_[i];
                const auto delta=std::abs(int64_t(c.position_actual_value.read())-int64_t(actual_raw[i]));
                const double dq=GetJointVelocity(config_.drives[i].id);
                const auto allowed_counts=cspHoldPositionTolerance(config_.drives[i]);
                if (delta>allowed_counts || !std::isfinite(dq) ||
                    std::abs(dq)>cspHoldVelocityTolerance(config_.drives[i])) {
                    motion_violation=true;
                    failure_delta=delta;
                    failure_dq=dq;
                    return reject(Result::JointStateError,delta>allowed_counts ?
                                  "preload_position_outside_stationary_tolerance" : "preload_velocity_not_stationary",i);
                }
                if (c.target_position.read()!=actual_raw[i])
                    return reject(Result::JointStateError,"target_position_changed",i);
                if ((torque_targets[i] && torque_targets[i].read()!=(from_cst ? held_torque[i] : 0)) ||
                    (torque_offsets[i] && torque_offsets[i].read()!=(from_cst ? held_torque_offset[i] : 0)))
                    return reject(Result::JointStateError,"held_torque_changed",i);
                if ((velocity_targets[i] && velocity_targets[i].read()!=0) ||
                    (velocity_offsets[i] && velocity_offsets[i].read()!=0))
                    return reject(Result::JointStateError,"velocity_output_not_zero",i);
            }
            return Result::NoError;
        };
        auto observed=ec_ptr_->getTimestamp();
        int fresh=0;
        while (std::chrono::steady_clock::now()<deadline) {
            WaitForSignal();
            const auto stamp=ec_ptr_->getTimestamp();
            if (stamp<observed) return fail(reject(Result::LostHeartbeat,"timestamp_regressed"));
            if (stamp==observed) continue;
            observed=stamp; ++fresh;
            rc=checkPreload(); if (rc!=Result::NoError) return fail(rc);
            if (from_cst && !mode_requested && fresh>=2) {
                // 至少两个完整主站周期已经发送预置位置；此刻仍保持旧 CST 力矩。
                std::lock_guard<std::mutex> lock(output_mutex_);
                if (safety_stop_.load()) return Result::LostHeartbeat;
                mode_requested=true;
                for (auto& c:drive_pdo_cache_) c.mode_of_operation.write(8);
                output_snapshot_.mode=8;
                fresh=0;
                continue;
            }
            if (fresh>=2 && (!from_cst || mode_requested) &&
                VerifyCspState(from_cst,simulation)==Result::NoError) {
                if (from_cst) {
                    // 6061 已全轴确认 CSP 后才停止旧力矩需求，整个过程从不下/上使能。
                    std::lock_guard<std::mutex> lock(output_mutex_);
                    if (safety_stop_.load()) return Result::LostHeartbeat;
                    for (size_t i=0;i<n;++i) {
                        if (torque_targets[i]) torque_targets[i].write(0);
                        if (torque_offsets[i]) torque_offsets[i].write(0);
                    }
                    clearVelocityOffsetLocked();
                    output_snapshot_.torque.resize(joint_count);
                    output_snapshot_.torque.data.setZero();
                }
                hold=target;
                return Result::NoError;
            }
        }
        return fail(reject(Result::JointStateError,"csp_confirmation_timeout_250ms"));
    } catch (const std::exception& e) {
        Logger::getInstance("Hardware")->error("CSP hold preparation failed: {}",e.what());
        return fail(reject(Result::JointStateError,"exception"));
    }
}

// ==========================================================================
// YAML 加载
// ==========================================================================

HardwareConfig Hardware::loadFromYAML(const std::string& yaml_file_path) {
    return LoadConfigFromNode(YAML::LoadFile(yaml_file_path));
}

HardwareConfig Hardware::LoadConfigFromNode(const YAML::Node& root) {
    // 纯解析阶段不初始化日志系统或连接共享内存。
    HardwareConfig config;
    const auto list = root["hardware"];
    if (!list || !list.IsSequence()) {
        throw std::runtime_error("Invalid hardware YAML: missing 'hardware' sequence");
    }
    for (const auto& node : list) {
        if (!node["type"]) continue;
        const auto type = node["type"].as<std::string>();
        if (type == "driver") config.drives.push_back(parseDrive(node));
        else if (type == "ft_sensor") config.ft_sensors.push_back(parseFTSensor(node));
        else if (type == "io") config.ios.push_back(parseIO(node));
    }
    return config;
}

HardwareConfig Hardware::LoadConfigFromYAML(const std::string& yaml_file_path) {
    return loadFromYAML(yaml_file_path);
}

// ==========================================================================
// 坐标变换辅助函数
// ==========================================================================

double Hardware::cntToUnit(const Drive& drive, int32_t raw_cnt) const {
    // 物理值 = (原始值 - 偏移) / pos_per_unit / ratio
    double raw = static_cast<double>(raw_cnt) - drive.transform.offset_pos_cnt;
    return raw / drive.transform.pos_per_unit / drive.transform.ratio;
}

int32_t Hardware::unitToCnt(const Drive& drive, double unit_val) const {
    const double scale = drive.transform.pos_per_unit * drive.transform.ratio;
    const double offset = drive.transform.offset_pos_cnt;
    const auto& limit = drive.limit;
    if (!std::isfinite(unit_val) || !std::isfinite(scale) || scale == 0 ||
        std::isnan(limit.lower) || std::isnan(limit.upper) ||
        limit.lower > limit.upper || unit_val < limit.lower || unit_val > limit.upper)
        throw std::out_of_range("Invalid hardware position or encoder transform");
    // 最近整数取整，避免浮点尾差被向零截断为整计数偏差。
    const double count = std::round(unit_val * scale) + offset;
    if (!std::isfinite(count) || count < std::numeric_limits<int32_t>::min() ||
        count > std::numeric_limits<int32_t>::max())
        throw std::out_of_range("Position exceeds encoder count range");
    const double first = limit.lower * scale + offset;
    const double last = limit.upper * scale + offset;
    const double lower = std::max(std::ceil(std::min(first, last)),
                                  double(std::numeric_limits<int32_t>::min()));
    const double upper = std::min(std::floor(std::max(first, last)),
                                  double(std::numeric_limits<int32_t>::max()));
    if (lower > upper)
        throw std::out_of_range("No encoder count inside joint position limits");
    return static_cast<int32_t>(std::clamp(count, lower, upper));
}

double Hardware::torqueToUnit(const Drive& drive, int16_t raw_torque) const {
    // 力矩物理值 = 原始值 / torque_per_unit
    return static_cast<double>(raw_torque) / drive.transform.torque_per_unit;
}

// ==========================================================================
// DriveInterface — 批量操作
// ==========================================================================

JntArray Hardware::GetPosition() {
    JntArray q(ModelJointCount());
    for (size_t i = 0; i < ModelJointCount(); ++i) {
        q(i) = GetJointPosition(DriveIdByModelIndex(i));
    }
    return q;
}

JntArray Hardware::GetCmdPosition() const {
    std::lock_guard<std::mutex> lock(output_mutex_);
    JntArray q(ModelJointCount());
    for (size_t i = 0; i < ModelJointCount(); ++i) {
        const auto id = DriveIdByModelIndex(i);
        const auto idx = getDriveIdx(id);
        if (idx < 0 || !drive_pdo_cache_[static_cast<size_t>(idx)].target_position) {
            throw std::runtime_error("Missing Target Position PDO for drive " + std::to_string(id));
        }
        const auto index = static_cast<size_t>(idx);
        q(i) = cntToUnit(config_.drives[index], drive_pdo_cache_[index].target_position.read());
    }
    return q;
}

JntArray Hardware::GetVelocity() {
    JntArray q_dot(ModelJointCount());
    for (size_t i = 0; i < ModelJointCount(); ++i) {
        q_dot(i) = GetJointVelocity(DriveIdByModelIndex(i));
    }
    return q_dot;
}

JntArray Hardware::GetTorque() {
    JntArray tau(ModelJointCount());
    for (size_t i = 0; i < ModelJointCount(); ++i) {
        tau(i) = GetJointTorque(DriveIdByModelIndex(i));
    }
    return tau;
}

JntArray Hardware::GetLoadTorque() {
    JntArray lt(ModelJointCount());
    for (size_t i = 0; i < ModelJointCount(); ++i) {
        lt(i) = GetJointLoadTorque(DriveIdByModelIndex(i));
    }
    return lt;
}

int32_t Hardware::velocityOffsetToCnt(const Drive& drive, double velocity) const {
    const double scale = drive.transform.vel_per_unit * drive.transform.ratio;
    const double raw = std::round(velocity * scale);
    if (!std::isfinite(velocity) || !std::isfinite(scale) || scale == 0 ||
        !std::isfinite(drive.limit.vel) || std::abs(velocity) > drive.limit.vel + 1e-9 ||
        !std::isfinite(raw) || raw < std::numeric_limits<int32_t>::min() ||
        raw > std::numeric_limits<int32_t>::max())
        throw std::out_of_range("Invalid CSP velocity feedforward: " + drive.joint_name);
    return static_cast<int32_t>(raw);
}

void Hardware::clearVelocityOffsetLocked() {
    if (!has_velocity_offset_) return;
    feedforward_stamp_ = 0;
    feedforward_dt_ = 0;
    feedforward_previous_.resize(0);
    feedforward_current_.resize(0);
    for (auto& cache : drive_pdo_cache_)
        if (cache.velocity_offset) cache.velocity_offset.write(0);
}

void Hardware::ClearVelocityOffset() {
    if (!has_velocity_offset_) return;
    std::lock_guard<std::mutex> lock(output_mutex_);
    clearVelocityOffsetLocked();
}

void Hardware::SetPosition(const JntArray& q) {
    if (safety_stop_.load()) return;
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (safety_stop_.load()) return;

    // 同一周期可重复发布，但微分始终使用上一不同周期的最终浮点目标。
    const uint32_t dt = has_velocity_feedforward_ ? GetDt() : 0;
    const long stamp = has_velocity_feedforward_ ? ec_ptr_->getTimestamp() : 0;
    const bool track = has_velocity_feedforward_ && output_snapshot_.mode == 8 &&
                       q.rows() == ModelJointCount() && dt > 0 && stamp > 0;
    const bool same_cycle = track && dt == feedforward_dt_ && stamp == feedforward_stamp_;
    // 共享内存时间戳只用于识别周期和断流，微分分母始终为主站标称周期。
    const bool adjacent = track && dt == feedforward_dt_ && feedforward_stamp_ > 0 &&
                          stamp > feedforward_stamp_ &&
                          (stamp - feedforward_stamp_) < 1.5 * dt;
    if (has_velocity_offset_) {
        std::fill(velocity_offset_counts_.begin(), velocity_offset_counts_.end(), 0);
        if (track) {
            feedforward_target_ = q;
            if (ApplyPositionCoupling(feedforward_target_) != Result::NoError)
                throw std::invalid_argument("Invalid CSP velocity feedforward coupling");
            const JntArray* base = same_cycle ? &feedforward_previous_ :
                                   adjacent ? &feedforward_current_ : nullptr;
            if (base && base->rows() == q.rows()) {
                for (size_t i = 0; i < ModelJointCount(); ++i) {
                    const auto idx = getDriveIdx(DriveIdByModelIndex(i));
                    if (idx < 0) throw std::invalid_argument("Velocity feedforward drive binding missing");
                    const auto& drive = config_.drives[idx];
                    if (drive.velocity_feedforward && drive_pdo_cache_[idx].mode_of_operation &&
                        drive_pdo_cache_[idx].mode_of_operation.read() == 8) {
                        const double vel = (feedforward_target_(i) - (*base)(i)) / (dt * 1e-6);
                        velocity_offset_counts_[idx] = velocityOffsetToCnt(drive, vel);
                    }
                }
            }
        }
    }
    // 全轴及联动目标预检完成后再发布 PDO，拒绝时保留上一完整输出。
    for (size_t i = 0; i < ModelJointCount() && i < q.rows(); ++i) {
        const auto id = DriveIdByModelIndex(i);
        unitToCnt(*findDriveById(id), q(i));
        for (const auto& mimic : mimic_drives_)
            if (mimic.source_id == id)
                unitToCnt(*findDriveById(mimic.id), mimic.multiplier * q(i) + mimic.offset);
    }
    for (size_t i = 0; i < ModelJointCount() && i < q.rows(); ++i) {
        writeCoupledJointPosition(DriveIdByModelIndex(i), q(i));
    }
    if (has_velocity_offset_) {
        for (size_t i = 0; i < drive_pdo_cache_.size(); ++i)
            if (drive_pdo_cache_[i].velocity_offset)
                drive_pdo_cache_[i].velocity_offset.write(velocity_offset_counts_[i]);
        if (track) {
            if (!same_cycle) {
                if (adjacent) feedforward_previous_ = feedforward_current_;
                else feedforward_previous_.resize(0);
            }
            feedforward_current_ = feedforward_target_;
            feedforward_stamp_ = stamp;
            feedforward_dt_ = dt;
        } else {
            feedforward_stamp_ = 0;
            feedforward_dt_ = 0;
            feedforward_previous_.resize(0);
            feedforward_current_.resize(0);
        }
    }
    output_snapshot_.position=q;
}

void Hardware::SetVelocity(const JntArray& q_dot) {
    for (size_t i = 0; i < ModelJointCount() && i < q_dot.rows(); ++i) {
        SetJointVelocity(DriveIdByModelIndex(i), q_dot(i));
    }
}

void Hardware::SetTorque(const JntArray& tau) {
    if (safety_stop_.load()) return;
    std::lock_guard<std::mutex> lock(output_mutex_);
    output_snapshot_.torque=tau;
    for (size_t i = 0; i < ModelJointCount() && i < tau.rows(); ++i) {
        SetJointTorque(DriveIdByModelIndex(i), tau(i));
    }
}

void Hardware::SetMode(int8_t mode) {
    if (safety_stop_.load()) return;
    std::lock_guard<std::mutex> lock(output_mutex_);
    clearVelocityOffsetLocked();
    output_snapshot_.mode=mode;
    for (auto& drive : config_.drives) {
        writeJointMode(drive.id, mode);
    }
}

void Hardware::SetEnabled() {
    if (safety_stop_.load()) return;
    ClearVelocityOffset();
    setDriverStates(0, drive_sm_state_.size(), DriveState::OperationEnabled);
}

void Hardware::LogDriveStatus() const {
    ScopedLogContext log_scope(log_context_);
    auto log_ptr = Logger::getInstance("Hardware");
    for (size_t i = 0; i < config_.drives.size(); ++i) {
        const auto& drive = config_.drives[i];
        const auto& status_pdo = drive_pdo_cache_[i].status_word;
        if (!status_pdo) {
            log_ptr->error("Enable check: joint='{}', drive={}, 0x6041 unavailable (PDO not mapped).",
                           drive.joint_name, drive.id);
            continue;
        }
        const auto raw = status_pdo.read();
        Statusword statusword;
        statusword.setFromRawStatusword(raw);
        log_ptr->error("Enable check: joint='{}', drive={}, 0x6041=0x{:04X}, state={}.",
                       drive.joint_name, drive.id, raw, statusword.getDriveStateString());
    }
}

void Hardware::SetDisabled() {
    for (auto& drive : config_.drives) {
        SetJointDisabled(drive.id);
    }
}

JntState Hardware::GetState() {
    JntState state = JntState::ENABLED;
    for (const auto& drive : config_.drives) {
        const JntState joint_state = GetJointState(drive.id);
        if (joint_state == JntState::ERROR) {
            return JntState::ERROR;
        }
        if (joint_state == JntState::DISABLED) {
            state = JntState::DISABLED;
        }
    }
    return state;
}

// ==========================================================================
// DriveInterface — 单关节操作（使用缓存 PDO 索引，无字符串查找）
// ==========================================================================

double Hardware::GetJointPosition(int32_t id) {
    auto idx = getDriveIdx(id);
    if (idx < 0) return 0.0;
    const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
    if (!cache.position_actual_value) return 0.0;
    return cntToUnit(config_.drives[static_cast<size_t>(idx)], cache.position_actual_value.read());
}

double Hardware::GetJointVelocity(int32_t id) {
    auto idx = getDriveIdx(id);
    if (idx < 0) return 0.0;
    const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
    if (!cache.velocity_actual_value) return 0.0;
    const auto& transform = config_.drives[static_cast<size_t>(idx)].transform;
    // 速度只做比例换算，不减去位置零点偏移。
    return static_cast<double>(cache.velocity_actual_value.read()) / transform.vel_per_unit / transform.ratio;
}

double Hardware::GetJointTorque(int32_t id) {
    auto idx = getDriveIdx(id);
    if (idx < 0) return 0.0;
    const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
    if (!cache.torque_actual_value) return 0.0;
    return torqueToUnit(config_.drives[static_cast<size_t>(idx)], cache.torque_actual_value.read());
}

double Hardware::GetJointLoadTorque(int32_t id) {
    auto idx = getDriveIdx(id);
    if (idx < 0) return 0.0;
    const auto& drive = config_.drives[static_cast<size_t>(idx)];
    const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];

    // 根据 torque_source 选择读取通道，对调用者透明
    if (drive.torque_source == TorqueSource::SecondaryPosition) {
        if (drive.transform.sensor_torque)
            return readJointSensorTorque(static_cast<size_t>(idx)).value_or(0.0);
        if (!cache.secondary_position_value) return 0.0;
        return static_cast<double>(cache.secondary_position_value.read()) / drive.transform.load_torque_per_unit;
    } else {
        if (!cache.load_torque_value) return 0.0;
        return static_cast<double>(cache.load_torque_value.read()) / drive.transform.load_torque_per_unit;
    }
}

std::optional<double> Hardware::GetJointSensorTorque(int32_t model_index) const {
    if (model_index < 0 || static_cast<size_t>(model_index) >= ModelJointCount()) {
        return std::nullopt;
    }
    const auto idx = getDriveIdx(DriveIdByModelIndex(static_cast<size_t>(model_index)));
    if (idx < 0) return std::nullopt;
    return readJointSensorTorque(static_cast<size_t>(idx));
}

std::optional<double> Hardware::readJointSensorTorque(size_t drive_index) const {
    const auto& sensor = drive_pdo_cache_[drive_index].secondary_position_value;
    const auto& calibration = config_.drives[drive_index].transform.sensor_torque;
    if (!sensor || !calibration) return std::nullopt;
    return calibration->toNm(sensor.read());
}

void Hardware::SetJointPosition(int32_t id, double pos) {
    if (safety_stop_.load()) return;
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (safety_stop_.load()) return;
    writeCoupledJointPosition(id, pos);
    clearVelocityOffsetLocked();
}

void Hardware::writeCoupledJointPosition(int32_t id, double pos) {
    for (const auto& mimic : mimic_drives_)
        if (mimic.id == id) return;
    const auto* drive = findDriveById(id);
    if (!drive) return;
    unitToCnt(*drive, pos);
    for (const auto& mimic : mimic_drives_)
        if (mimic.source_id == id)
            unitToCnt(*findDriveById(mimic.id), mimic.multiplier * pos + mimic.offset);
    writeJointPosition(id, pos);
    for (const auto& mimic : mimic_drives_)
        if (mimic.source_id == id)
            writeJointPosition(mimic.id, mimic.multiplier * pos + mimic.offset);
}

void Hardware::writeJointPosition(int32_t id, double pos) {
    auto idx = getDriveIdx(id);
    if (idx < 0) return;
    const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
    if (!cache.target_position) return;
    cache.target_position.write(unitToCnt(config_.drives[static_cast<size_t>(idx)], pos));
}

void Hardware::SetJointVelocity(int32_t id, double vel) {
    auto idx = getDriveIdx(id);
    if (idx < 0) return;
    const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
    if (!cache.target_velocity) return;
    // 速度使用独立比例，不包含位置零点偏移。
    double raw_val = vel * config_.drives[static_cast<size_t>(idx)].transform.vel_per_unit *
                     config_.drives[static_cast<size_t>(idx)].transform.ratio;
    cache.target_velocity.write(static_cast<int32_t>(raw_val));
}

void Hardware::SetJointTorque(int32_t id, double tau) {
    auto idx = getDriveIdx(id);
    if (idx < 0) return;
    const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
    if (!cache.target_torque) return;
    cache.target_torque.write(
        static_cast<int16_t>(tau * config_.drives[static_cast<size_t>(idx)].transform.torque_per_unit));
}

void Hardware::SetJointMode(int32_t id, int8_t mode) {
    std::lock_guard<std::mutex> lock(output_mutex_);
    clearVelocityOffsetLocked();
    writeJointMode(id, mode);
}

void Hardware::writeJointMode(int32_t id, int8_t mode) {
    auto idx = getDriveIdx(id);
    if (idx < 0) return;
    const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
    if (!cache.mode_of_operation) return;
    cache.mode_of_operation.write(mode);
}

JntState Hardware::GetJointState(int32_t id) {
    const auto idx = getDriveIdx(id);
    if (idx < 0) {
        return JntState::ERROR;
    }

    const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
    if (!cache.status_word) {
        return JntState::ERROR;
    }

    Statusword statusword;
    statusword.setFromRawStatusword(cache.status_word.read());
    switch (statusword.getDriveState()) {
        case DriveState::OperationEnabled:
            return JntState::ENABLED;
        case DriveState::FaultReactionActive:
        case DriveState::Fault:
        case DriveState::NA:
            return JntState::ERROR;
        default:
            return JntState::DISABLED;
    }
}

// ==========================================================================
// CiA 402 状态机 
// ==========================================================================

Controlword Hardware::getNextStateTransitionControlword(
    const DriveState& requestedDriveState,
    const DriveState& currentDriveState) {
    Controlword controlword;
    controlword.setAllFalse();
    switch (requestedDriveState) {
        case DriveState::SwitchOnDisabled:
            switch (currentDriveState) {
                case DriveState::SwitchOnDisabled:
                    break;
                case DriveState::ReadyToSwitchOn:
                    controlword.setStateTransition7(); break;
                case DriveState::SwitchedOn:
                    controlword.setStateTransition10(); break;
                case DriveState::OperationEnabled:
                    controlword.setStateTransition9(); break;
                case DriveState::QuickStopActive:
                    controlword.setStateTransition12(); break;
                case DriveState::Fault:
                    controlword.setStateTransition15(); break;
                default: break;
            }
            break;

        case DriveState::ReadyToSwitchOn:
            switch (currentDriveState) {
                case DriveState::SwitchOnDisabled:
                    controlword.setStateTransition2(); break;
                case DriveState::ReadyToSwitchOn:
                    break;
                case DriveState::SwitchedOn:
                    controlword.setStateTransition6(); break;
                case DriveState::OperationEnabled:
                    controlword.setStateTransition8(); break;
                case DriveState::QuickStopActive:
                    controlword.setStateTransition12(); break;
                case DriveState::Fault:
                    controlword.setStateTransition15(); break;
                default: break;
            }
            break;

        case DriveState::SwitchedOn:
            switch (currentDriveState) {
                case DriveState::SwitchOnDisabled:
                    controlword.setStateTransition2(); break;
                case DriveState::ReadyToSwitchOn:
                    controlword.setStateTransition3(); break;
                case DriveState::SwitchedOn:
                    break;
                case DriveState::OperationEnabled:
                    controlword.setStateTransition5(); break;
                case DriveState::QuickStopActive:
                    controlword.setStateTransition12(); break;
                case DriveState::Fault:
                    controlword.setStateTransition15(); break;
                default: break;
            }
            break;

        case DriveState::OperationEnabled:
            switch (currentDriveState) {
                case DriveState::SwitchOnDisabled:
                    controlword.setStateTransition2(); break;
                case DriveState::ReadyToSwitchOn:
                    controlword.setStateTransition3(); break;
                case DriveState::SwitchedOn:
                    controlword.setStateTransition4(); break;
                case DriveState::OperationEnabled:
                    break;
                case DriveState::QuickStopActive:
                    controlword.setStateTransition12(); break;
                case DriveState::Fault:
                    controlword.setStateTransition15(); break;
                default: break;
            }
            break;

        case DriveState::QuickStopActive:
            switch (currentDriveState) {
                case DriveState::SwitchOnDisabled:
                    controlword.setStateTransition2(); break;
                case DriveState::ReadyToSwitchOn:
                    controlword.setStateTransition3(); break;
                case DriveState::SwitchedOn:
                    controlword.setStateTransition4(); break;
                case DriveState::OperationEnabled:
                    controlword.setStateTransition11(); break;
                case DriveState::QuickStopActive:
                    break;
                case DriveState::Fault:
                    controlword.setStateTransition15(); break;
                default: break;
            }
            break;

        default: break;
    }
    return controlword;
}

// ==========================================================================
// 驱动器状态切换 
// ==========================================================================

void Hardware::engageStateMachine(size_t idx) {
    auto& sm = drive_sm_state_[idx];
    auto& cache = drive_pdo_cache_[idx];
    if (!cache.status_word || !cache.control_word) return;
    if (safety_stop_.load() && sm.targetState == DriveState::OperationEnabled) {
        cache.control_word.write(0x0002);
        return;
    }

    Statusword statusword;
    statusword.setFromRawStatusword(cache.status_word.read());
    DriveState currentState = statusword.getDriveState();

    // 已达目标状态，连续确认 3 次后标记成功（与 old_drive 一致）
    if (currentState == sm.targetState) {
        sm.numOfSuccessfulReadings++;
        if (sm.numOfSuccessfulReadings >= 3) {
            sm.conductStateChange = false;
            sm.numOfSuccessfulReadings = 0;
            sm.stateChangeSuccessful = true;
        }
        return;  // 状态已达目标，不再发送控制字
    }

    sm.numOfSuccessfulReadings = 0;

    // 距上次控制字变更需等待 20ms（与 old_drive 20000us 一致）
    auto now = std::chrono::system_clock::now();
    auto since = std::chrono::duration_cast<std::chrono::microseconds>(
        now - sm.lastCwChangeTime).count();
    if (since < 20000) return;

    Controlword controlword =
        getNextStateTransitionControlword(sm.targetState, currentState);
    cache.control_word.write(controlword.getRawControlword());
    sm.lastCwChangeTime = now;
}

bool Hardware::setDriverState(size_t idx, const DriveState targetState) {
    return setDriverStates(idx, idx + 1, targetState);
}

bool Hardware::setDriverStates(size_t begin, size_t end, DriveState targetState) {
    {
        // 批量发布目标，保证后台线程在同一轮开始推进所有驱动器。
        std::lock_guard<std::mutex> lock(sm_mutex_);
        const auto now = std::chrono::system_clock::now();
        for (size_t i = begin; i < end; ++i) {
            auto& sm = drive_sm_state_[i];
            sm.stateChangeSuccessful = false;
            sm.targetState = targetState;
            sm.lastCwChangeTime = now;
            sm.numOfSuccessfulReadings = 0;
            sm.conductStateChange = true;
        }
    }

    // 统一等待，超时不再随驱动器数量累加。
    const auto timeout = std::chrono::milliseconds(
        targetState == DriveState::OperationEnabled ? 250 : 150);
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (true) {
        {
            std::lock_guard<std::mutex> lock(sm_mutex_);
            bool allSuccessful = true;
            for (size_t i = begin; i < end; ++i) {
                allSuccessful = allSuccessful && drive_sm_state_[i].stateChangeSuccessful;
            }
            if (allSuccessful) return true;
        }
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void Hardware::smWorkingThread() {
    ScopedLogContext log_scope(log_context_);
    while (sm_thread_running_) {
        {
            std::lock_guard<std::mutex> lock(sm_mutex_);
            for (size_t i = 0; i < drive_sm_state_.size(); ++i) {
                if (drive_sm_state_[i].conductStateChange) {
                    engageStateMachine(i);
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void Hardware::SetJointEnabled(int32_t id) {
    if (safety_stop_.load()) return;
    auto idx = getDriveIdx(id);
    if (idx < 0) return;
    ClearVelocityOffset();
    setDriverState(static_cast<size_t>(idx), DriveState::OperationEnabled);
}

void Hardware::SetJointDisabled(int32_t id) {
    auto idx = getDriveIdx(id);
    if (idx < 0) return;
    ClearVelocityOffset();
    setDriverState(static_cast<size_t>(idx), DriveState::SwitchOnDisabled);
}

std::string Hardware::getJointName(int32_t model_index) {
    if (model_index < 0 || static_cast<size_t>(model_index) >= ModelJointCount()) {
        return "";
    }
    const int32_t drive_id = DriveIdByModelIndex(static_cast<size_t>(model_index));
    auto idx = getDriveIdx(drive_id);
    if (idx < 0) return "";
    return config_.drives[static_cast<size_t>(idx)].joint_name;
}

// ==========================================================================
// Joint binding 接口实现
// ==========================================================================

Result Hardware::SetJointBinding(const std::vector<int32_t>& model_index_to_drive_id) {
    auto log_ptr = Logger::getInstance("Hardware");
    if (model_index_to_drive_id.empty()) {
        log_ptr->error("SetJointBinding failed: mapping table is empty");
        return Result::IllegalParameter;
    }
    if (model_index_to_drive_id.size() > config_.drives.size()) {
        log_ptr->error("SetJointBinding failed: model joint count ({}) > hardware drive count ({})",
                       model_index_to_drive_id.size(), config_.drives.size());
        return Result::IllegalParameter;
    }

    // 检查每个 drive id 都存在且不重复
    std::set<int32_t> seen;
    for (size_t model_index = 0; model_index < model_index_to_drive_id.size(); ++model_index) {
        const int32_t drive_id = model_index_to_drive_id[model_index];
        auto idx = getDriveIdx(drive_id);
        if (idx < 0) {
            log_ptr->error("SetJointBinding failed: model index {} references unknown drive id {}",
                           model_index, drive_id);
            return Result::IllegalParameter;
        }
        if (!seen.insert(drive_id).second) {
            log_ptr->error("SetJointBinding failed: duplicated drive id {} at model index {}",
                           drive_id, model_index);
            return Result::IllegalParameter;
        }
    }

    model_index_to_drive_id_ = model_index_to_drive_id;
    log_ptr->info("SetJointBinding success: model_index_to_drive_id=[{}]",
                  formatDriveIdList(model_index_to_drive_id_));
    return Result::NoError;
}

void Hardware::ConfigureMimicJoints(const std::vector<MimicJoint>& joints) {
    std::vector<MimicDrive> next;
    for (const auto& mimic : joints) {
        const auto target = drive_name_to_index_.find(mimic.name);
        if (target == drive_name_to_index_.end()) continue;
        const auto source = drive_name_to_index_.find(mimic.source);
        if (source == drive_name_to_index_.end())
            throw std::invalid_argument("Mimic source has no hardware mapping: " + mimic.source);
        if (target == source || !std::isfinite(mimic.multiplier) || !std::isfinite(mimic.offset))
            throw std::invalid_argument("Invalid mimic hardware mapping: " + mimic.name);
        next.push_back({config_.drives[target->second].id, config_.drives[source->second].id,
                        mimic.multiplier, mimic.offset});
    }
    mimic_drives_ = std::move(next);
}

Result Hardware::ApplyPositionCoupling(JntArray& q) const {
    if (mimic_drives_.empty()) return Result::NoError;
    if (q.rows() != ModelJointCount()) return Result::UnmatchedJointsNumber;
    for (const auto& mimic : mimic_drives_) {
        size_t source = ModelJointCount(), target = ModelJointCount();
        for (size_t i = 0; i < ModelJointCount(); ++i) {
            if (DriveIdByModelIndex(i) == mimic.source_id) source = i;
            if (DriveIdByModelIndex(i) == mimic.id) target = i;
        }
        if (source == ModelJointCount() || target == ModelJointCount())
            return Result::UnmatchedJointsNumber;
        q(target) = mimic.multiplier * q(source) + mimic.offset;
        if (!std::isfinite(q(target))) return Result::ParameterNanOrInf;
    }
    return Result::NoError;
}

void Hardware::ClearJointBinding() {
    model_index_to_drive_id_.clear();
    auto log_ptr = Logger::getInstance("Hardware");
    log_ptr->info("Joint binding cleared; hardware will use default drive order");
}

std::vector<int32_t> Hardware::GetJointBinding() const {
    return model_index_to_drive_id_;
}

int Hardware::GetDriveNum() const {
    return static_cast<int>(config_.drives.size());
}

std::vector<int32_t> Hardware::GetDriveIds() const {
    std::vector<int32_t> ids;
    ids.reserve(config_.drives.size());
    for (const auto& drive : config_.drives) {
        ids.push_back(drive.id);
    }
    return ids;
}

// ==========================================================================
// FTSensorInterface（使用缓存 PDO 索引，无字符串查找）
// ==========================================================================

Wrench Hardware::GetWrench() {
    if (ft_sensor_pdo_cache_.empty()) {
        return Wrench::Zero();
    }

    const auto& cache = ft_sensor_pdo_cache_[0];
    const auto& ft = config_.ft_sensors[0];

    // 安全读取 PDO 通道：未绑定 → 返回 0.0
    auto safeRead = [](const PdoEntry<int16_t>& entry) -> double {
        return entry ? static_cast<double>(entry.read()) : 0.0;
    };

    return Wrench(
        rocos::Vector(safeRead(cache.fx) + ft.offset.force.x(),
                    safeRead(cache.fy) + ft.offset.force.y(),
                    safeRead(cache.fz) + ft.offset.force.z()),
        rocos::Vector(safeRead(cache.tx) + ft.offset.torque.x(),
                    safeRead(cache.ty) + ft.offset.torque.y(),
                    safeRead(cache.tz) + ft.offset.torque.z())
    );
}

// ==========================================================================
// IOInteface（使用缓存 PDO 索引，无字符串查找）
// ==========================================================================

bool Hardware::GetDigitalInput(int32_t id, int32_t channel) {
    // 1. 先在 IO 模块中查找
    {
        auto idx = getIOIdx(id);
        if (idx >= 0) {
            const auto& io = config_.ios[static_cast<size_t>(idx)];
            if (channel < 0 || channel >= io.digital_in_channels) return false;
            const auto& cache = io_pdo_cache_[static_cast<size_t>(idx)];
            if (!cache.digital_inputs) return false;
            return (cache.digital_inputs.read() >> channel) & 0x01;
        }
    }

    // 2. 在驱动器中查找（驱动器自带 DI）
    {
        auto idx = getDriveIdx(id);
        if (idx >= 0) {
            const auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
            if (!cache.digital_inputs) return false;
            return (cache.digital_inputs.read() >> channel) & 0x01;
        }
    }

    return false;
}

void Hardware::SetDigitalOutput(int32_t id, int32_t channel, bool value) {
    // 1. 先在 IO 模块中查找
    {
        auto idx = getIOIdx(id);
        if (idx >= 0) {
            const auto& io = config_.ios[static_cast<size_t>(idx)];
            if (channel < 0 || channel >= io.digital_out_channels) return;
            auto& cache = io_pdo_cache_[static_cast<size_t>(idx)];
            if (!cache.digital_outputs_input || !cache.digital_outputs) return;
            int32_t current = cache.digital_outputs_input.read();
            if (value) {
                current |= (1 << channel);
            } else {
                current &= ~(1 << channel);
            }
            cache.digital_outputs.write(current);
            return;
        }
    }

    // 2. 在驱动器中查找（驱动器自带 DO）
    {
        auto idx = getDriveIdx(id);
        if (idx >= 0) {
            auto& cache = drive_pdo_cache_[static_cast<size_t>(idx)];
            if (!cache.digital_outputs_input || !cache.digital_outputs) return;
            int32_t current = cache.digital_outputs_input.read();
            if (value) {
                current |= (1 << channel);
            } else {
                current &= ~(1 << channel);
            }
            cache.digital_outputs.write(current);
            return;
        }
    }
}

double Hardware::GetAnalogInput(int32_t id, int32_t channel) {
    // 1. 先在 IO 模块中查找
    {
        auto idx = getIOIdx(id);
        if (idx >= 0) {
            const auto& io = config_.ios[static_cast<size_t>(idx)];
            if (channel < 0 || channel >= io.analog_in_channels) return 0.0;
            const auto& cache = io_pdo_cache_[static_cast<size_t>(idx)];
            if (!cache.analog_inputs) return 0.0;
            return static_cast<double>(cache.analog_inputs.read());
        }
    }

    return 0.0;
}

void Hardware::SetAnalogOutput(int32_t id, int32_t channel, double value) {
    // 1. 先在 IO 模块中查找
    {
        auto idx = getIOIdx(id);
        if (idx >= 0) {
            const auto& io = config_.ios[static_cast<size_t>(idx)];
            if (channel < 0 || channel >= io.analog_out_channels) return;
            auto& cache = io_pdo_cache_[static_cast<size_t>(idx)];
            if (!cache.analog_outputs) return;
            cache.analog_outputs.write(static_cast<int16_t>(value));
            return;
        }
    }
}

// ==========================================================================
// 查找表构建（初始化阶段）
// ==========================================================================

void Hardware::buildIDLookupTables() {
    // Lambda: 根据 items 的 id 构建 max_id+1 大小的 vector，哨兵值 -1
    auto build = [](const auto& items, std::vector<int32_t>& table) {
        table.clear();
        if (items.empty()) return;
        int32_t max_id = -1;
        for (const auto& item : items) {
            if (item.id > max_id) max_id = item.id;
        }
        if (max_id < 0) return;
        table.assign(static_cast<size_t>(max_id) + 1, -1);
        for (size_t i = 0; i < items.size(); ++i) {
            table[static_cast<size_t>(items[i].id)] = static_cast<int32_t>(i);
        }
    };

    build(config_.drives, drive_id_to_index_);
    build(config_.ft_sensors, ft_sensor_id_to_index_);
    build(config_.ios, io_id_to_index_);

    // 名称查找仍用 unordered_map（string key 无法用 vector）
    drive_name_to_index_.clear();
    for (size_t i = 0; i < config_.drives.size(); ++i) {
        drive_name_to_index_[config_.drives[i].joint_name] = i;
    }
}

void Hardware::buildPDOCache() {
    auto log_ptr = Logger::getInstance("Hardware");

    // ========== 1. 驱动器 PDO 索引缓存 ==========
    drive_pdo_cache_.resize(config_.drives.size());
    for (size_t i = 0; i < config_.drives.size(); ++i) {
        const auto& drive = config_.drives[i];
        auto& cache = drive_pdo_cache_[i];
        const int sid = drive.id;

        // 输入 PDO（从站 → 主站）
        if (!drive.inputs.status_word.empty())
            cache.status_word = PdoEntry<uint16_t>::input(*ec_ptr_, sid, drive.inputs.status_word);
        if (!drive.inputs.position_actual_value.empty())
            cache.position_actual_value =
                PdoEntry<int32_t>::input(*ec_ptr_, sid, drive.inputs.position_actual_value);
        if (!drive.inputs.velocity_actual_value.empty())
            cache.velocity_actual_value =
                PdoEntry<int32_t>::input(*ec_ptr_, sid, drive.inputs.velocity_actual_value);
        if (!drive.inputs.torque_actual_value.empty())
            cache.torque_actual_value =
                PdoEntry<int16_t>::input(*ec_ptr_, sid, drive.inputs.torque_actual_value);
        if (!drive.inputs.load_torque_value.empty())
            cache.load_torque_value = PdoEntry<int16_t>::input(*ec_ptr_, sid, drive.inputs.load_torque_value);
        if (!drive.inputs.secondary_position_value.empty())
            cache.secondary_position_value =
                PdoEntry<int32_t>::input(*ec_ptr_, sid, drive.inputs.secondary_position_value);
        if (!drive.inputs.digital_inputs.empty())
            cache.digital_inputs = PdoEntry<int32_t>::input(*ec_ptr_, sid, drive.inputs.digital_inputs);
        if (!drive.inputs.digital_outputs.empty())
            cache.digital_outputs_input =
                PdoEntry<int32_t>::input(*ec_ptr_, sid, drive.inputs.digital_outputs);

        // 6061 可选：缺少或类型错误不影响位置控制，但禁止阻抗接管。
        try {
            cache.mode_display = PdoEntry<int8_t>::input(*ec_ptr_, sid, "Mode of operation display");
            if (cache.mode_display) {
                const auto index = ec_ptr_->findSlaveInputVarIdByName(sid, "Mode of operation display");
                const auto& descriptor = ec_ptr_->ecatBus->slaves[sid].input_vars[index];
                if (descriptor.index && (descriptor.index != 0x6061 || descriptor.sub_index != 0))
                    cache.mode_display = {};
            }
        } catch (...) { cache.mode_display = {}; }
        // 输出 PDO（主站 → 从站）
        if (!drive.outputs.control_word.empty())
            cache.control_word = PdoEntry<uint16_t>::output(*ec_ptr_, sid, drive.outputs.control_word);
        if (!drive.outputs.mode_of_operation.empty())
            cache.mode_of_operation =
                PdoEntry<int8_t>::output(*ec_ptr_, sid, drive.outputs.mode_of_operation);
        if (!drive.outputs.target_position.empty())
            cache.target_position = PdoEntry<int32_t>::output(*ec_ptr_, sid, drive.outputs.target_position);
        if (!drive.outputs.target_velocity.empty())
            cache.target_velocity = PdoEntry<int32_t>::output(*ec_ptr_, sid, drive.outputs.target_velocity);
        if (!drive.outputs.velocity_offset.empty()) {
            const auto& name = drive.outputs.velocity_offset;
            if (name == drive.outputs.target_position || name == drive.outputs.target_velocity ||
                name == drive.outputs.target_torque || name == drive.outputs.control_word ||
                name == drive.outputs.mode_of_operation || name == drive.outputs.digital_outputs)
                throw std::invalid_argument("Velocity Offset must use a distinct PDO: " + drive.joint_name);
            cache.velocity_offset = PdoEntry<int32_t>::output(*ec_ptr_, sid, name);
            if (!cache.velocity_offset)
                throw std::invalid_argument("Configured Velocity Offset PDO missing: " + drive.joint_name);
            const auto var = ec_ptr_->findSlaveOutputVarIdByName(sid, name);
            const auto& descriptor = ec_ptr_->ecatBus->slaves[sid].output_vars[var];
            if (descriptor.index && (descriptor.index != 0x60b1 || descriptor.sub_index != 0))
                throw std::invalid_argument("Velocity Offset must map to 0x60B1:00: " + drive.joint_name);
        } else if (sid >= 0 && sid < ec_ptr_->ecatBus->slave_num) {
            // 未配置开关的已映射 0x60B1 仍周期清零，兼容仅映射的驱动。
            const auto& slave = ec_ptr_->ecatBus->slaves[sid];
            for (int j = 0; j < slave.output_var_num; ++j) {
                const auto& descriptor = slave.output_vars[j];
                const bool matches = descriptor.index == 0x60b1 && descriptor.sub_index == 0;
                const bool legacy_name = descriptor.index == 0 &&
                                         std::string(descriptor.name) == "Velocity Offset";
                if (!matches && !legacy_name) continue;
                cache.velocity_offset = PdoEntry<int32_t>::output(*ec_ptr_, sid, descriptor.name);
                if (!cache.velocity_offset)
                    throw std::invalid_argument("Cannot clear inactive Velocity Offset PDO: " + drive.joint_name);
                break;
            }
        }
        if (drive.velocity_feedforward &&
            (drive.outputs.velocity_offset.empty() || !cache.velocity_offset || !cache.target_position || !cache.mode_of_operation))
            throw std::invalid_argument("CSP velocity feedforward requires mapped mode, position and velocity offset: " + drive.joint_name);
        has_velocity_offset_ = has_velocity_offset_ || bool(cache.velocity_offset);
        has_velocity_feedforward_ = has_velocity_feedforward_ || drive.velocity_feedforward;
        if (!drive.outputs.target_torque.empty())
            cache.target_torque = PdoEntry<int16_t>::output(*ec_ptr_, sid, drive.outputs.target_torque);
        if (!drive.outputs.digital_outputs.empty())
            cache.digital_outputs = PdoEntry<int32_t>::output(*ec_ptr_, sid, drive.outputs.digital_outputs);

        // 关键 PDO 变量未找到时记录警告
        if (!cache.position_actual_value) {
            log_ptr->warn("Drive {}: position_actual_value PDO entry is missing (var='{}')", sid,
                          drive.inputs.position_actual_value);
        }
        if (!cache.control_word) {
            log_ptr->warn("Drive {}: control_word PDO entry is missing (var='{}')", sid,
                          drive.outputs.control_word);
        }
    }

    // ========== 2. 力传感器 PDO 索引缓存 ==========
    ft_sensor_pdo_cache_.resize(config_.ft_sensors.size());
    for (size_t i = 0; i < config_.ft_sensors.size(); ++i) {
        const auto& ft = config_.ft_sensors[i];
        auto& cache = ft_sensor_pdo_cache_[i];
        const int sid = ft.id;

        if (!ft.inputs.fx.empty()) cache.fx = PdoEntry<int16_t>::input(*ec_ptr_, sid, ft.inputs.fx);
        if (!ft.inputs.fy.empty()) cache.fy = PdoEntry<int16_t>::input(*ec_ptr_, sid, ft.inputs.fy);
        if (!ft.inputs.fz.empty()) cache.fz = PdoEntry<int16_t>::input(*ec_ptr_, sid, ft.inputs.fz);
        if (!ft.inputs.tx.empty()) cache.tx = PdoEntry<int16_t>::input(*ec_ptr_, sid, ft.inputs.tx);
        if (!ft.inputs.ty.empty()) cache.ty = PdoEntry<int16_t>::input(*ec_ptr_, sid, ft.inputs.ty);
        if (!ft.inputs.tz.empty()) cache.tz = PdoEntry<int16_t>::input(*ec_ptr_, sid, ft.inputs.tz);
    }

    // ========== 3. IO 模块 PDO 索引缓存 ==========
    io_pdo_cache_.resize(config_.ios.size());
    for (size_t i = 0; i < config_.ios.size(); ++i) {
        const auto& io = config_.ios[i];
        auto& cache = io_pdo_cache_[i];
        const int sid = io.id;

        if (!io.inputs.digital_inputs.empty())
            cache.digital_inputs = PdoEntry<int32_t>::input(*ec_ptr_, sid, io.inputs.digital_inputs);
        if (!io.inputs.digital_outputs.empty())
            cache.digital_outputs_input = PdoEntry<int32_t>::input(*ec_ptr_, sid, io.inputs.digital_outputs);
        if (!io.inputs.analog_inputs.empty())
            cache.analog_inputs = PdoEntry<int16_t>::input(*ec_ptr_, sid, io.inputs.analog_inputs);
        if (!io.outputs.digital_outputs.empty())
            cache.digital_outputs = PdoEntry<int32_t>::output(*ec_ptr_, sid, io.outputs.digital_outputs);
        if (!io.outputs.analog_outputs.empty())
            cache.analog_outputs = PdoEntry<int16_t>::output(*ec_ptr_, sid, io.outputs.analog_outputs);
    }
}

// ==========================================================================
// 配置查询
// ==========================================================================

const Drive* Hardware::findDriveById(int32_t id) const {
    auto idx = getDriveIdx(id);
    return (idx >= 0) ? &config_.drives[static_cast<size_t>(idx)] : nullptr;
}

const Drive* Hardware::findDriveByName(const std::string& name) const {
    auto it = drive_name_to_index_.find(name);
    if (it == drive_name_to_index_.end()) {
        return nullptr;
    }
    return &config_.drives[it->second];
}

const FTSensor* Hardware::findFTSensorById(int32_t id) const {
    auto idx = getFTSensorIdx(id);
    return (idx >= 0) ? &config_.ft_sensors[static_cast<size_t>(idx)] : nullptr;
}

const IO* Hardware::findIOById(int32_t id) const {
    auto idx = getIOIdx(id);
    return (idx >= 0) ? &config_.ios[static_cast<size_t>(idx)] : nullptr;
}

HardwareType Hardware::getHardwareType(int32_t slave_id) const {
    if (getDriveIdx(slave_id) >= 0) {
        return HardwareType::Driver;
    }
    if (getFTSensorIdx(slave_id) >= 0) {
        return HardwareType::FTSensor;
    }
    if (getIOIdx(slave_id) >= 0) {
        return HardwareType::IO;
    }
    // 默认返回 Driver 类型
    return HardwareType::Driver;
}

}  // namespace rocos

namespace rocos {
std::vector<JointDerivativeLimits> Hardware::GetJointDerivativeLimits() const {
    std::vector<JointDerivativeLimits> limits;
    limits.reserve(ModelJointCount());
    for (size_t i = 0; i < ModelJointCount(); ++i) {
        const auto* drive = findDriveById(DriveIdByModelIndex(i));
        if (!drive) return {};
        const auto& l = drive->limit;
        limits.push_back({l.acc, l.jerk, l.deceleration == 0 ? l.acc : l.deceleration,
                          l.velocity_offset, l.torque_rate, l.following_error});
    }
    return limits;
}
}  // namespace rocos

namespace rocos {
std::vector<TorqueControlLimits> Hardware::GetTorqueControlLimits() const {
    std::vector<TorqueControlLimits> limits;
    for (size_t i=0; i<ModelJointCount(); ++i) {
        const auto* drive=findDriveById(DriveIdByModelIndex(i));
        if (!drive || !std::isfinite(drive->transform.torque_per_unit) || drive->transform.torque_per_unit==0) return {};
        // 已发布对象索引时必须核对 CiA402 语义，旧主站无索引时沿用明确的 PDO 名称。
        auto matches=[&](const std::string& name, uint16_t index, bool output) {
            if (name.empty()) return false;
            const auto id=output ? ec_ptr_->findSlaveOutputVarIdByName(drive->id,name)
                                 : ec_ptr_->findSlaveInputVarIdByName(drive->id,name);
            if (id<0) return false;
            const auto& slave=ec_ptr_->ecatBus->slaves[drive->id];
            const auto& descriptor=output ? slave.output_vars[id] : slave.input_vars[id];
            return !descriptor.index || (descriptor.index==index && descriptor.sub_index==0);
        };
        const auto cacheIndex=getDriveIdx(drive->id);
        if (cacheIndex<0 || !drive_pdo_cache_[cacheIndex].mode_display ||
            !matches(drive->inputs.status_word,0x6041,false) ||
            !matches(drive->inputs.position_actual_value,0x6064,false) ||
            !matches(drive->inputs.velocity_actual_value,0x606c,false) ||
            !matches(drive->inputs.torque_actual_value,0x6077,false) ||
            !matches(drive->outputs.mode_of_operation,0x6060,true) ||
            !matches(drive->outputs.target_position,0x607a,true) ||
            !matches(drive->outputs.target_torque,0x6071,true))
            return {};
        const auto& l=drive->limit;
        limits.push_back({l.lower,l.upper,l.vel,
            std::min(l.effort,32767.0/std::abs(drive->transform.torque_per_unit)),l.torque_rate});
    }
    return limits;
}

Result Hardware::ReadTorqueControlFeedback(TorqueControlFeedback& feedback) {
    // 用同一主站时间戳校验位置/速度/实际力矩/模式与状态字的一致性。
    for (int attempt=0; attempt<3; ++attempt) {
        const auto before=ec_ptr_->getTimestamp();
        auto rc=ReadFeedbackSnapshot(feedback.sample);
        if (rc!=Result::NoError) return rc;
        feedback.modes.resize(ModelJointCount());
        feedback.status.resize(ModelJointCount());
        for (size_t i=0;i<ModelJointCount();++i) {
            const auto index=getDriveIdx(DriveIdByModelIndex(i));
            if (index<0) return Result::JointStateError;
            const auto& c=drive_pdo_cache_[index];
            if (!c.mode_display || !c.status_word || !c.torque_actual_value ||
                !c.target_torque || !c.mode_of_operation || !c.target_position)
                return Result::ResourceUnavailable;
            feedback.modes[i]=c.mode_display.read();
            feedback.status[i]=c.status_word.read();
        }
        if (before==ec_ptr_->getTimestamp() && feedback.sample.source_time_us==static_cast<uint64_t>(before))
            return CheckFeedbackFreshness(uint64_t(GetDt())*20);
    }
    return Result::LostHeartbeat;
}

void Hardware::ConfigureCycleTimeout(uint32_t cycles) {
    cycle_timeout_ms_=std::max<uint32_t>(1,(uint64_t(GetDt())*cycles+999)/1000);
}
void Hardware::RequestSafetyStop() noexcept {
    safety_stop_.store(true);
    // 独立监督线程只发布 CiA402 Quick Stop，不等待主站或驱动确认。
    for (auto& cache:drive_pdo_cache_)
        if (cache.control_word) cache.control_word.write(0x0002);
    try { ClearVelocityOffset(); } catch (...) {}
}
#ifdef ROCOS_ENABLE_TRACE
// Sample the actual PDO slots after UpdateCmd. A stable stamp is only a
// best-effort consistency check; the v2 bus does not publish an atomic frame.
void CycleSampler::sample(HardwareInterface* hardware, trace::Cycle& cycle) noexcept {
    auto* hw = dynamic_cast<Hardware*>(hardware);
    if (!hw) return;
    const auto& shm = *hw->ec_ptr_;
    cycle.dt_us = hw->GetDt();
    cycle.source_us = shm.getTimestamp();
    cycle.heartbeat_ns = atomicLoad(shm.ecatBus->heartbeat_mono_ns);
    cycle.count = std::min<size_t>(hw->ModelJointCount(), std::size(cycle.joints));
    const auto missing = std::numeric_limits<double>::quiet_NaN();
    for (size_t i = 0; i < cycle.count; ++i) {
        auto& j = cycle.joints[i];
        const auto id = hw->DriveIdByModelIndex(i);
        const int idx = hw->getDriveIdx(id);
        if (idx < 0) {
            cycle.count = 0;
            return;
        }
        const auto& p = hw->drive_pdo_cache_[idx];
        const auto& drive = hw->config_.drives[idx];
        const auto& scale = drive.transform;
        j.position = p.position_actual_value ? hw->GetJointPosition(id) : missing;
        j.velocity = p.velocity_actual_value ? hw->GetJointVelocity(id) : missing;
        j.torque = p.torque_actual_value ? hw->GetJointTorque(id) : missing;
        const bool load = drive.torque_source == TorqueSource::SecondaryPosition
                              ? bool(p.secondary_position_value) : bool(p.load_torque_value);
        j.load = load ? hw->GetJointLoadTorque(id) : missing;
        j.status_word = p.status_word ? p.status_word.read() : missing;
        j.mode = p.mode_of_operation ? p.mode_of_operation.read() : missing;
        j.position_target = p.target_position ? hw->cntToUnit(drive, p.target_position.read()) : missing;
        j.velocity_target = p.target_velocity ? p.target_velocity.read() / scale.vel_per_unit / scale.ratio : missing;
        j.torque_target = p.target_torque ? hw->torqueToUnit(drive, p.target_torque.read()) : missing;
        j.following_error = j.mode == 8 ? j.position_target - j.position : missing;
    }
    if (cycle.source_us != static_cast<uint64_t>(shm.getTimestamp())) cycle.flags |= 1;
}
#endif

OutputSnapshot Hardware::GetOutputSnapshot() const {
    std::lock_guard<std::mutex> lock(output_mutex_);
    return output_snapshot_;
}
Result Hardware::CheckFeedbackFreshness(uint64_t max_age_us) const {
    const auto stamp=ec_ptr_->getTimestamp();
    const auto now=std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    if (stamp<=0 || stamp>now || uint64_t(now-stamp)>max_age_us) return Result::LostHeartbeat;
    return Result::NoError;
}
Result Hardware::ReadFeedbackSnapshot(FeedbackSnapshot& snapshot) {
    // 缺少必需 PDO 不能伪装成零位置/零速度的有效反馈。
    for (size_t i=0;i<ModelJointCount();++i) {
        const auto index=getDriveIdx(DriveIdByModelIndex(i));
        if (index<0) return Result::JointStateError;
        const auto& cache=drive_pdo_cache_[static_cast<size_t>(index)];
        if (!cache.position_actual_value || !cache.velocity_actual_value) return Result::JointStateError;
    }
    for (int attempt=0; attempt<3; ++attempt) {
        const auto before=ec_ptr_->getTimestamp();
        auto rc=HardwareInterface::ReadFeedbackSnapshot(snapshot);
        if (rc!=Result::NoError) return rc;
        const auto after=ec_ptr_->getTimestamp();
        if (before==after) {
            snapshot.source_time_us=after;
            return CheckFeedbackFreshness(uint64_t(GetDt())*20);
        }
    }
    return Result::LostHeartbeat;
}
} // namespace rocos
