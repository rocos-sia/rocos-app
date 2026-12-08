// 单臂只读对照：关节传感器、驱动器实际力矩与辨识模型重力。
#include <gflags/gflags.h>

#include <array>
#include <thread>

#include "experiment_common.hpp"
#include "identified_joint_impedance.hpp"
#include "src/pdo_entry.hpp"

DEFINE_string(config, "", "Identified impedance YAML for this arm");
DEFINE_double(duration, 10.0, "Capture duration in seconds at about 100 Hz");
DEFINE_string(output, "", "New CSV file");
DEFINE_bool(check_only, false, "Validate model and calibration without opening shared memory");

namespace {
using namespace rocos;
using experiment::Clock;
using experiment::require;
#ifdef ROCOS_TORQUE_COMPARE_LEFT
constexpr int kMasterId = 0;
constexpr char kArm[] = "left";
constexpr char kJointPrefix[] = "Left_Joint";
#else
constexpr int kMasterId = 1;
constexpr char kArm[] = "right";
constexpr char kJointPrefix[] = "Right_Joint";
#endif
constexpr size_t kJointCount = 7;
constexpr double kStaticVelocity = 0.01;  // rad/s
constexpr auto kSamplePeriod = std::chrono::milliseconds(10);

template <typename T>
PdoEntry<T> input(SharedMemoryConfig& bus, const Drive& drive, const std::string& name) {
    require(!name.empty(), "Unconfigured input PDO: " + drive.joint_name);
    auto entry = PdoEntry<T>::input(bus, drive.id, name);
    require(bool(entry), "Missing input PDO '" + name + "': " + drive.joint_name);
    return entry;
}

void requireLiveBus(const SharedMemoryConfig& bus) {
    require(bus.getBusCurrentState() == ECAT_STATE_OP, "EtherCAT master is not in OP");
    const auto heartbeat = atomicLoad(bus.ecatBus->heartbeat_mono_ns);
    const auto now = monotonicNs();
    require(heartbeat != 0 && now >= heartbeat && now - heartbeat <= 250000000ULL,
            "EtherCAT master heartbeat is stale");
}

struct JointInputs {
    PdoEntry<int32_t> position, velocity, sensor;
    PdoEntry<uint16_t> status;
    PdoEntry<int16_t> drive_torque;
};

void capture(IdentifiedJointImpedanceController& model, const std::vector<Drive>& drives) {
    SharedMemoryConfig bus(kMasterId);
    if (!bus.connect(/*readOnly=*/true))
        throw std::runtime_error("Cannot read EtherCAT shared memory: " + bus.lastError());
    requireLiveBus(bus);
    std::array<JointInputs, kJointCount> inputs;
    for (size_t j = 0; j < drives.size(); ++j) {
        const auto& d = drives[j];
        inputs[j] = {input<int32_t>(bus, d, d.inputs.position_actual_value),
                     input<int32_t>(bus, d, d.inputs.velocity_actual_value),
                     input<int32_t>(bus, d, d.inputs.secondary_position_value),
                     input<uint16_t>(bus, d, d.inputs.status_word),
                     input<int16_t>(bus, d, d.inputs.torque_actual_value)};
    }

    Eigen::VectorXd q(kJointCount), dq(kJointCount);
    std::array<int32_t, kJointCount> mv{};
    std::array<uint16_t, kJointCount> status{};
    std::array<int16_t, kJointCount> drive_raw{};
    std::array<size_t, kJointCount> nonzero_voltage{};
    experiment::File csv(nullptr, std::fclose);
    const auto start = Clock::now();
    long last_cycle = 0;
    size_t samples = 0;
    for (auto next = start;
         std::chrono::duration<double>(next - start).count() < FLAGS_duration;
         next = Clock::now() + kSamplePeriod) {
        std::this_thread::sleep_until(next);
        requireLiveBus(bus);
        const long cycle = bus.getTimestamp();
        if (cycle == 0 || cycle == last_cycle) continue;
        for (size_t j = 0; j < drives.size(); ++j) {
            const auto& transform = drives[j].transform;
            const auto& pdo = inputs[j];
            status[j] = pdo.status.read();
            q[j] = (static_cast<double>(pdo.position.read()) - transform.offset_pos_cnt) /
                   transform.pos_per_unit / transform.ratio;
            dq[j] = static_cast<double>(pdo.velocity.read()) / transform.vel_per_unit / transform.ratio;
            mv[j] = pdo.sensor.read();
            drive_raw[j] = pdo.drive_torque.read();
        }
        // 周期跨界时跳过这次采样，避免混用两个周期的输入。
        if (bus.getTimestamp() != cycle) continue;
        last_cycle = cycle;

        const auto& predicted = model.gravityTorque(q);
        const bool stationary = dq.cwiseAbs().maxCoeff() <= kStaticVelocity;
        const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
        if (!csv) {
            csv = experiment::createOutput(FLAGS_output);
            std::fputs("time_s,joint,q_rad,dq_rad_s,statusword,stationary,sensor_mv,sensor_nm,"
                       "model_gravity_nm,residual_nm,drive_torque_raw,drive_torque_nm\n", csv.get());
        }
        for (size_t j = 0; j < drives.size(); ++j) {
            const auto& transform = drives[j].transform;
            const double measured = transform.sensor_torque->toNm(mv[j]);
            const double drive_nm = static_cast<double>(drive_raw[j]) / transform.torque_per_unit;
            nonzero_voltage[j] += mv[j] != 0;
            std::fprintf(csv.get(), "%.6f,%s,%.9g,%.9g,%u,%d,%d,%.9g,%.9g,%.9g,%d,%.9g\n",
                         elapsed, drives[j].joint_name.c_str(), q[j], dq[j], unsigned(status[j]),
                         int(stationary), mv[j], measured, predicted[j], measured - predicted[j],
                         int(drive_raw[j]), drive_nm);
        }
        ++samples;
    }
    require(samples > 0, "No fresh input samples");
    experiment::finishOutput(csv.get());
    for (size_t j = 0; j < drives.size(); ++j)
        if (nonzero_voltage[j] == 0)
            std::cerr << "Warning: " << drives[j].joint_name << " sensor PDO was 0 mV in every sample\n";
    std::cout << "Saved " << samples << ' ' << kArm << "-arm samples to " << FLAGS_output << '\n';
}
}  // namespace

int main(int argc, char** argv) {
    gflags::ParseCommandLineFlags(&argc, &argv, true);
    try {
        require(argc == 1 && !FLAGS_config.empty(), "--config is required");
        require(std::isfinite(FLAGS_duration) && FLAGS_duration > 0, "--duration must be positive");
        require(FLAGS_check_only || !FLAGS_output.empty(), "--output is required for capture");
        IdentifiedJointImpedanceController model(FLAGS_config);
        const auto& config = model.config();
        require(config.jointNames.size() == kJointCount, "Expected seven joints for this arm");
        const auto drives = experiment::orderedDrives(Hardware::LoadConfigFromYAML(config.hardware),
                                                       config.jointNames);
        for (size_t j = 0; j < drives.size(); ++j) {
            const auto& d = drives[j];
            const auto expected = kJointPrefix + std::to_string(j + 1);
            require(d.joint_name == expected, "Expected joint " + expected + ", got " + d.joint_name);
            require(d.transform.sensor_torque.has_value(), "Missing sensor calibration: " + d.joint_name);
            require(!d.inputs.secondary_position_value.empty(), "Missing sensor PDO name: " + d.joint_name);
            require(!d.inputs.torque_actual_value.empty(), "Missing drive torque PDO name: " + d.joint_name);
        }
        if (FLAGS_check_only) {
            (void)model.gravityTorque(Eigen::VectorXd::Zero(kJointCount));
            std::cout << "Validated " << kArm << "-arm model and seven sensor calibrations (no hardware connection)\n";
        } else {
            capture(model, drives);
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << kArm << "-arm torque comparison: " << error.what() << '\n';
        return 1;
    }
}
