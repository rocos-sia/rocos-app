#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN

#include <sys/wait.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cstring>
#include <iostream>
#include <thread>

#include "src/hardware.hpp"
#include "src/pdo_entry.hpp"
#include "test/doctest.h"

namespace {
int nextBusId() {
    static int next = 100000 + static_cast<int>(getpid()) * 10;
    return next++;
}

struct BusFixture {
    const int id = nextBusId();
    rocos::SharedMemoryConfig master{id};

    explicit BusFixture(int drive_count = 1, int extra_bytes = 0) {
        REQUIRE(master.createSharedMemory());
        REQUIRE(master.createPdDataMemoryProvider(8 * drive_count + 8 + extra_bytes,
                                                  8 * drive_count + 8 + extra_bytes));
        auto& bus = *master.ecatBus;
        bus.slave_num = drive_count;
        bus.dt = 1000;
        // 未知主站状态及只有少量 PDO 都是有效布局，不能再用扫描特征推断结构位置。
        bus.current_state = 0;
        for (int i = 0; i < drive_count; ++i) {
            auto& slave = bus.slaves[i];
            slave.id = i;
            std::strcpy(slave.name, "test drive");
            slave.input_var_num = 2;
            slave.output_var_num = 2;
            descriptor(slave.input_vars[0], "status", 8 * i + 1, 2);
            descriptor(slave.input_vars[1], "position", 8 * i + 3, 4);
            descriptor(slave.output_vars[0], "control", 8 * i + 1, 2);
            descriptor(slave.output_vars[1], "target", 8 * i + 3, 4);
            master.setSlaveInputVarValue<uint16_t>(i, 0, 0x40);
            master.setSlaveInputVarValue<int32_t>(i, 1, 123);
        }
        REQUIRE(master.publishReady());
    }

    static void descriptor(rocos::PdVar& var, const char* name, int offset, int size) {
        std::strcpy(var.name, name);
        var.offset = offset;
        var.size = size;
    }
};
}  // namespace

TEST_CASE_FIXTURE(BusFixture, "App PDO entries handle unaligned bytes and reject incorrect types") {
    rocos::SharedMemoryConfig client(id);
    REQUIRE(client.connect());
    CHECK(client.header->abi_version == 2);
    CHECK(reinterpret_cast<char*>(client.ecatBus) - reinterpret_cast<char*>(client.header) ==
          sizeof(rocos::ShmHeader));
    CHECK(client.getBusCurrentState() == 0);
    auto input = rocos::PdoEntry<int32_t>::input(client, 0, "position");
    auto output = rocos::PdoEntry<int32_t>::output(client, 0, "target");
    REQUIRE(static_cast<bool>(input));
    REQUIRE(static_cast<bool>(output));
    CHECK(input.read() == 123);
    output.write(-456);
    CHECK(master.getSlaveOutputVarValue<int32_t>(0, 1) == -456);
    CHECK_THROWS_AS(input.write(7), std::logic_error);
    CHECK_THROWS_AS(rocos::PdoEntry<int16_t>::input(client, 0, "position"), std::out_of_range);
    CHECK_THROWS_AS(rocos::PdoEntry<int32_t>::input(client, 1, "position"), std::out_of_range);
    const auto missing = rocos::PdoEntry<int32_t>::input(client, 0, "absent");
    CHECK_FALSE(static_cast<bool>(missing));
    CHECK_THROWS_AS(missing.read(), std::logic_error);
    rocos::SharedMemoryConfig monitor(id);
    REQUIRE(monitor.connect(true));
    CHECK(rocos::PdoEntry<int32_t>::input(monitor, 0, "position").read() == 123);
    const auto read_only = rocos::PdoEntry<int32_t>::output(monitor, 0, "target");
    CHECK_THROWS_AS(read_only.write(1), std::out_of_range);
}

TEST_CASE_FIXTURE(BusFixture, "Real Hardware connects to a v2 master in another process") {
    REQUIRE(master.notifyClients());
    const pid_t child = fork();
    REQUIRE(child >= 0);
    if (child == 0) {
        // 子进程单独连接映射；_exit 避免析构 fork 继承的主站资源。
        try {
            rocos::HardwareConfig config;
            rocos::Drive drive;
            drive.id = 0;
            drive.inputs.status_word = "status";
            drive.inputs.position_actual_value = "position";
            drive.outputs.control_word = "control";
            drive.outputs.target_position = "target";
            // 此夹具直接用码值作为位置，覆盖测试中的 -789 指令。
            drive.limit.lower = -1000;
            drive.limit.upper = 1000;
            config.drives.push_back(drive);
            rocos::FTSensor sensor;
            sensor.id = 0;
            sensor.inputs.fx = "status";
            config.ft_sensors.push_back(sensor);
            rocos::IO io;
            io.id = 0;
            io.digital_in_channels = io.digital_out_channels = 8;
            io.analog_in_channels = io.analog_out_channels = 1;
            io.inputs.digital_inputs = io.inputs.digital_outputs = "position";
            io.inputs.analog_inputs = "status";
            io.outputs.digital_outputs = "target";
            io.outputs.analog_outputs = "control";
            config.ios.push_back(io);
            bool ok = false;
            {
                rocos::Hardware hardware(config, id);
                auto* client = rocos::EcatConfig::getInstance(id);
                ok = hardware.GetDt() == 1000 && hardware.GetJointPosition(0) == 123 &&
                     client->getSlaveOutputVarValue<int32_t>(0, 1) == 123 &&
                     hardware.GetWrench().force.x() == 64 && hardware.GetDigitalInput(0, 0) &&
                     hardware.GetAnalogInput(0, 0) == 64;
                hardware.SetDigitalOutput(0, 2, true);
                ok = ok && client->getSlaveOutputVarValue<int32_t>(0, 1) == 127;
                hardware.SetAnalogOutput(0, 0, -2);
                hardware.SetJointPosition(0, -789);
            }
            rocos::EcatConfig::getInstance(id)->disconnect();
            _exit(ok ? 0 : 1);
        } catch (const std::exception& error) {
            std::cerr << error.what() << std::endl;
            _exit(2);
        }
    }
    int status = 0;
    REQUIRE(waitpid(child, &status, 0) == child);
    REQUIRE(WIFEXITED(status));
    CHECK(WEXITSTATUS(status) == 0);
    CHECK(master.getSlaveOutputVarValue<int32_t>(0, 1) == -789);
    CHECK(master.getSlaveOutputVarValue<int16_t>(0, 0) == -2);
}

TEST_CASE_FIXTURE(BusFixture, "Hardware velocity ignores the position offset") {
    int32_t raw = 0;
    double expectedVelocity = 0.0;
    SUBCASE("Stationary") {}
    SUBCASE("Positive velocity") {
        raw = 200;
        expectedVelocity = 2.0;
    }
    SUBCASE("Negative velocity") {
        raw = -200;
        expectedVelocity = -2.0;
    }
    master.setSlaveInputVarValue<int32_t>(0, 1, raw);
    REQUIRE(master.notifyClients());
    const pid_t child = fork();
    REQUIRE(child >= 0);
    if (child == 0) {
        try {
            rocos::HardwareConfig config;
            rocos::Drive drive;
            drive.id = 0;
            drive.inputs.status_word = "status";
            // 同一模拟 PDO 数值分别验证位置和速度换算，不连接真实硬件。
            drive.inputs.position_actual_value = "position";
            drive.inputs.velocity_actual_value = "position";
            drive.outputs.control_word = "control";
            drive.transform.offset_pos_cnt = 100;
            drive.transform.pos_per_unit = 50.0;
            drive.transform.vel_per_unit = 50.0;
            drive.transform.ratio = 2.0;
            config.drives.push_back(drive);
            bool ok = false;
            {
                rocos::Hardware hardware(config, id);
                ok = hardware.GetJointVelocity(0) == expectedVelocity &&
                     hardware.GetVelocity()(0) == expectedVelocity &&
                     hardware.GetJointPosition(0) == expectedVelocity - 1.0;
            }
            rocos::EcatConfig::getInstance(id)->disconnect();
            _exit(ok ? 0 : 1);
        } catch (const std::exception& error) {
            std::cerr << error.what() << std::endl;
            _exit(2);
        }
    }
    int status = 0;
    REQUIRE(waitpid(child, &status, 0) == child);
    REQUIRE(WIFEXITED(status));
    CHECK(WEXITSTATUS(status) == 0);
}

TEST_CASE_FIXTURE(BusFixture, "App compatibility include rejects an incompatible ABI without exiting") {
    master.header->abi_version = 1;
    rocos::SharedMemoryConfig client(id);
    CHECK_FALSE(client.connect());
    CHECK(client.ecatBus == nullptr);
    CHECK_FALSE(client.lastError().empty());
    CHECK_THROWS_AS(rocos::EcatConfig::getInstance(id), std::runtime_error);
    master.header->abi_version = 2;
    CHECK(client.connect());
}

TEST_CASE("Hardware enables all drive state machines together") {
    bool stalled = false;
    bool slow_enable = false;
    SUBCASE("All drives must receive each transition before any drive advances") {}
    SUBCASE("A stalled first drive does not delay the remaining drives") { stalled = true; }
    SUBCASE("Delayed operation-enabled feedback can arrive after 150 ms") { slow_enable = true; }

    BusFixture bus(3);
    auto& master = bus.master;
    REQUIRE(master.notifyClients());
    const pid_t child = fork();
    REQUIRE(child >= 0);
    if (child == 0) {
        try {
            rocos::HardwareConfig config;
            // 配置顺序与从站索引不同；整机使能仍须覆盖所有驱动器。
            for (int id : {0, 2, 1}) {
                rocos::Drive drive;
                drive.id = id;
                drive.inputs.status_word = "status";
                drive.outputs.control_word = "control";
                config.drives.push_back(drive);
            }
            bool ok = false;
            {
                rocos::Hardware hardware(config, bus.id);
                hardware.SetJointBinding({1});
                const auto start = std::chrono::steady_clock::now();
                hardware.SetEnabled();
                const auto elapsed = std::chrono::steady_clock::now() - start;
                ok = hardware.GetJointState(1) == rocos::JntState::ENABLED &&
                     hardware.GetJointState(2) == rocos::JntState::ENABLED &&
                     hardware.GetJointState(0) ==
                         (stalled ? rocos::JntState::DISABLED : rocos::JntState::ENABLED);
                if (stalled) {
                    ok = ok && elapsed >= std::chrono::milliseconds(250) &&
                         elapsed < std::chrono::milliseconds(400);
                } else {
                    ok = ok && elapsed < std::chrono::milliseconds(250);
                }
                if (slow_enable) ok = ok && elapsed >= std::chrono::milliseconds(150);
                if (!stalled) {
                    // 重复使能也要完成状态确认。
                    hardware.SetEnabled();
                    ok = ok && hardware.GetJointState(0) == rocos::JntState::ENABLED;
                }
            }
            rocos::EcatConfig::getInstance(bus.id)->disconnect();
            _exit(ok ? 0 : 1);
        } catch (const std::exception& error) {
            std::cerr << error.what() << std::endl;
            _exit(2);
        }
    }

    const uint16_t commands[] = {0x06, 0x07, 0x0f};
    const uint16_t states[] = {0x21, 0x23, 0x27};
    int stage = 0;
    int status = 0;
    pid_t finished = 0;
    auto enable_feedback_time = std::chrono::steady_clock::time_point{};
    // 只模拟 PDO 状态反馈，不连接真实 EtherCAT 主站或硬件。
    while ((finished = waitpid(child, &status, WNOHANG)) == 0) {
        if (stalled) {
            for (int id : {1, 2}) {
                const auto control = master.getSlaveOutputVarValue<uint16_t>(id, 0);
                for (int i = 0; i < 3; ++i) {
                    if (control == commands[i]) master.setSlaveInputVarValue(id, 0, states[i]);
                }
            }
        } else if (stage < 3) {
            bool allReady = true;
            for (int id = 0; id < 3; ++id) {
                allReady =
                    allReady && master.getSlaveOutputVarValue<uint16_t>(id, 0) == commands[stage];
            }
            if (allReady && (!slow_enable || stage < 2 ||
                             std::chrono::steady_clock::now() >= enable_feedback_time)) {
                if (slow_enable && stage == 0)
                    enable_feedback_time = std::chrono::steady_clock::now() +
                                           std::chrono::milliseconds(160);
                for (int id = 0; id < 3; ++id) master.setSlaveInputVarValue(id, 0, states[stage]);
                ++stage;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    REQUIRE(finished == child);
    REQUIRE(WIFEXITED(status));
    CHECK(WEXITSTATUS(status) == 0);
    if (!stalled) CHECK(stage == 3);
}

TEST_CASE("Hardware mimic position commands follow source commands in user units") {
    BusFixture bus(3);
    REQUIRE(bus.master.notifyClients());
    rocos::HardwareConfig config;
    // 源在最后，且映射顺序不同；不能依赖向量或硬件的排列顺序。
    for (int id : {2, 0, 1}) {
        rocos::Drive drive;
        drive.id = id;
        drive.joint_name = "joint_" + std::to_string(id);
        drive.inputs.position_actual_value = "position";
        drive.outputs.target_position = "target";
        drive.transform.pos_per_unit = 1000;
        config.drives.push_back(drive);
    }
    {
        rocos::Hardware hardware(config, bus.id);
        REQUIRE(hardware.SetJointBinding({2, 1, 0}) == rocos::Result::NoError);
        hardware.ConfigureMimicJoints({{"joint_2", "joint_0", -2, 0.5},
                                       {"joint_1", "joint_0", 0, 0.25},
                                       {"display_only", "joint_0", 3, 0}});
        rocos::JntArray command(3);
        command.data << 0.99, 0.88, 0.125;
        auto coupled = command;
        REQUIRE(hardware.ApplyPositionCoupling(coupled) == rocos::Result::NoError);
        CHECK(coupled(0) == doctest::Approx(0.25));
        CHECK(coupled(1) == doctest::Approx(0.25));
        hardware.SetPosition(command);
        CHECK(bus.master.getSlaveOutputVarValue<int32_t>(0, 1) == 125);
        CHECK(bus.master.getSlaveOutputVarValue<int32_t>(2, 1) == 250);
        CHECK(bus.master.getSlaveOutputVarValue<int32_t>(1, 1) == 250);
        hardware.SetJointPosition(2, 12);
        CHECK(bus.master.getSlaveOutputVarValue<int32_t>(2, 1) == 250);
        hardware.SetJointPosition(0, -0.25);
        CHECK(bus.master.getSlaveOutputVarValue<int32_t>(2, 1) == 1000);
        CHECK(bus.master.getSlaveOutputVarValue<int32_t>(1, 1) == 250);
        CHECK_THROWS(hardware.ConfigureMimicJoints({{"joint_2", "missing", 1, 0}}));
        hardware.SetJointPosition(2, 12);
        CHECK(bus.master.getSlaveOutputVarValue<int32_t>(2, 1) == 1000);
    }
    rocos::EcatConfig::getInstance(bus.id)->disconnect();
}

TEST_CASE("Hardware converts independent position velocity torque and load PDO scales") {
    bool secondary = false;
    bool has_sensor = true;
    bool calibrated = true;
    SUBCASE("Analog feedback and independent calibrated torque sensor") {}
    SUBCASE("Secondary position provides calibrated load feedback") { secondary = true; }
    SUBCASE("Secondary position remains selectable for legacy load feedback") {
        secondary = true;
        calibrated = false;
    }
    SUBCASE("Mapped auxiliary PDO without calibration") { calibrated = false; }
    SUBCASE("No PDO mapping for the torque sensor") { has_sensor = false; }
    BusFixture bus(1, 8);
    auto& master = bus.master;
    auto& slave = master.ecatBus->slaves[0];
    slave.input_var_num = has_sensor ? 6 : 5;
    BusFixture::descriptor(slave.input_vars[2], "velocity", 7, 4);
    BusFixture::descriptor(slave.input_vars[3], "torque", 11, 2);
    BusFixture::descriptor(slave.input_vars[4], "load", 13, 2);
    if (has_sensor) BusFixture::descriptor(slave.input_vars[5], "sensor", 15, 4);
    slave.output_var_num = 4;
    BusFixture::descriptor(slave.output_vars[2], "target velocity", 7, 4);
    BusFixture::descriptor(slave.output_vars[3], "target torque", 11, 2);
    master.setSlaveInputVarValue<uint16_t>(0, 0, 0x40);
    master.setSlaveInputVarValue<int32_t>(0, 1, 300);
    master.setSlaveInputVarValue<int32_t>(0, 2, -120);
    master.setSlaveInputVarValue<int16_t>(0, 3, -20);
    master.setSlaveInputVarValue<int16_t>(0, 4, 80);
    if (has_sensor) master.setSlaveInputVarValue<int32_t>(0, 5, calibrated ? 2476 : -80000);
    REQUIRE(master.publishReady());
    REQUIRE(master.notifyClients());
    const pid_t child = fork();
    REQUIRE(child >= 0);
    if (child == 0) {
        try {
            auto yaml = YAML::Load(R"(hardware:
  - id: 0
    type: driver
    transform: {pos_per_unit: 50, vel_per_unit: -20, torque_per_unit: 4, load_torque_per_unit: 8, ratio: 2, offset_pos_cnt: 100}
    inputs: {status_word: status, position_actual_value: position, velocity_actual_value: velocity, torque_actual_value: torque, load_torque_value: load, secondary_position_value: sensor}
    outputs: {control_word: control, target_position: target, target_velocity: target velocity, target_torque: target torque}
)");
            if (calibrated)
                yaml["hardware"][0]["transform"]["sensor_torque"] = YAML::Load("{offset_mv: 2496, nm_per_mv: -0.05}");
            auto config = rocos::Hardware::LoadConfigFromNode(yaml);
            auto& drive = config.drives[0];
            if (secondary) drive.torque_source = rocos::TorqueSource::SecondaryPosition;
            bool ok = false;
            {
                rocos::Hardware hardware(config, bus.id);
                const double load_torque = secondary ? (calibrated ? 1.0 : -10000.0) : 10.0;
                ok = hardware.GetPosition()(0) == 2.0 && hardware.GetJointPosition(0) == 2.0 &&
                     hardware.GetVelocity()(0) == 3.0 && hardware.GetJointVelocity(0) == 3.0 &&
                     hardware.GetTorque()(0) == -5.0 && hardware.GetJointTorque(0) == -5.0 &&
                     hardware.GetLoadTorque()(0) == load_torque &&
                     hardware.GetJointLoadTorque(0) == load_torque;
                const auto sensor_torque = hardware.GetJointSensorTorque(0);
                ok = ok && (has_sensor && calibrated ? sensor_torque == 1.0 : !sensor_torque) &&
                     !hardware.GetJointSensorTorque(-1) && !hardware.GetJointSensorTorque(1);
                if (has_sensor && calibrated) {
                    master.setSlaveInputVarValue<int32_t>(0, 5, 2496);
                    ok = ok && hardware.GetJointSensorTorque(0) == 0.0;
                    master.setSlaveInputVarValue<int32_t>(0, 5, 2516);
                    ok = ok && hardware.GetJointSensorTorque(0) == -1.0;
                }
                rocos::JntArray value(1);
                value(0) = -2.0;
                hardware.SetPosition(value);
                hardware.SetVelocity(value);
                hardware.SetTorque(value);
                ok = ok && master.getSlaveOutputVarValue<int32_t>(0, 1) == -100 &&
                     master.getSlaveOutputVarValue<int32_t>(0, 2) == 80 &&
                     master.getSlaveOutputVarValue<int16_t>(0, 3) == -8;
                hardware.SetJointPosition(0, 1.0);
                hardware.SetJointVelocity(0, 1.0);
                hardware.SetJointTorque(0, 1.0);
                ok = ok && master.getSlaveOutputVarValue<int32_t>(0, 1) == 200 &&
                     master.getSlaveOutputVarValue<int32_t>(0, 2) == -40 &&
                     master.getSlaveOutputVarValue<int16_t>(0, 3) == 4;
            }
            rocos::EcatConfig::getInstance(bus.id)->disconnect();
            _exit(ok ? 0 : 1);
        } catch (const std::exception& error) {
            std::cerr << error.what() << std::endl;
            _exit(2);
        }
    }
    int status = 0;
    REQUIRE(waitpid(child, &status, 0) == child);
    REQUIRE(WIFEXITED(status));
    CHECK(WEXITSTATUS(status) == 0);
}

TEST_CASE("CSP position difference feeds only selected Velocity Offset PDO") {
    BusFixture bus(2, 40);
    auto& master = bus.master;
    for (int i = 0; i < 2; ++i) {
        auto& slave = master.ecatBus->slaves[i];
        slave.output_var_num = 5;
        bus.descriptor(slave.output_vars[2], "target velocity", 17 + i * 12, 4);
        slave.output_vars[2].index = 0x60ff;
        bus.descriptor(slave.output_vars[3], "Velocity Offset", 21 + i * 12, 4);
        slave.output_vars[3].index = 0x60b1;
        bus.descriptor(slave.output_vars[4], "mode", 25 + i * 12, 1);
        master.setSlaveOutputVarValue<int32_t>(i, 3, 1234);
    }
    REQUIRE(master.notifyClients());
    rocos::HardwareConfig config;
    for (int i = 0; i < 2; ++i) {
        rocos::Drive drive;
        drive.id = i;
        drive.joint_name = "joint_" + std::to_string(i);
        drive.inputs.status_word = "status";
        drive.inputs.position_actual_value = "position";
        drive.outputs.control_word = "control";
        drive.outputs.target_position = "target";
        drive.outputs.target_velocity = "target velocity";
        drive.outputs.mode_of_operation = "mode";
        drive.transform.pos_per_unit = 1000;
        drive.transform.vel_per_unit = -100;
        drive.transform.ratio = 2;
        drive.transform.offset_pos_cnt = 123;
        drive.limit.vel = 3;
        if (i == 0) {
            drive.velocity_feedforward = true;
            drive.outputs.velocity_offset = "Velocity Offset";
        }
        config.drives.push_back(drive);
    }
    {
        rocos::Hardware hardware(config, bus.id);
        REQUIRE(hardware.SetJointBinding({1, 0}) == rocos::Result::NoError);
        hardware.SetMode(8);
        auto offset = [&](int i) { return master.getSlaveOutputVarValue<int32_t>(i, 3); };
        CHECK(offset(0) == 0);
        CHECK(offset(1) == 0);
        rocos::JntArray q(2);
        q.data << .2, -.1;
        master.ecatBus->timestamp = 1000;
        hardware.SetPosition(q);
        CHECK(offset(0) == 0);
        master.ecatBus->timestamp = 2000;
        q(1) += .0005;
        q(0) += .0005;
        hardware.SetPosition(q);
        CHECK(offset(0) == -100);
        CHECK(offset(1) == 0);
        q(1) += .00025;
        hardware.SetPosition(q);
        CHECK(offset(0) == -150);
        hardware.SetPosition(q);
        CHECK(offset(0) == -150);
        master.ecatBus->timestamp = 3000;
        q(1) += .0005;
        hardware.SetPosition(q);
        CHECK(offset(0) == -100);
        hardware.SetJointVelocity(0, .4);
        CHECK(master.getSlaveOutputVarValue<int32_t>(0, 2) == -80);
        CHECK(offset(0) == -100);
        master.ecatBus->timestamp = 6000;
        hardware.SetPosition(q);
        CHECK(offset(0) == 0);
        master.ecatBus->timestamp = 7000;
        auto invalid = q;
        invalid(1) += .01;
        const auto position = master.getSlaveOutputVarValue<int32_t>(0, 1);
        CHECK_THROWS_AS(hardware.SetPosition(invalid), std::out_of_range);
        CHECK(master.getSlaveOutputVarValue<int32_t>(0, 1) == position);
        CHECK(offset(0) == 0);
        q(1) += .0005;
        hardware.SetPosition(q);
        CHECK(offset(0) == -100);
        hardware.SetMode(10);
        CHECK(offset(0) == 0);
        hardware.SetPosition(q);
        CHECK(offset(0) == 0);
        hardware.SetMode(8);
        hardware.SetPosition(q);
        CHECK(offset(0) == 0);
        master.ecatBus->timestamp = 8000;
        q(1) += .0005;
        hardware.SetPosition(q);
        CHECK(offset(0) == -100);
        master.ecatBus->timestamp = 9000;
        hardware.SetPosition(q);
        CHECK(offset(0) == 0);
        master.ecatBus->timestamp = 10000;
        q(1) += .0005;
        hardware.SetPosition(q);
        CHECK(offset(0) == -100);
        hardware.RequestSafetyStop();
        CHECK(offset(0) == 0);
        CHECK(master.getSlaveOutputVarValue<uint16_t>(0, 0) == 2);
    }
    rocos::EcatConfig::getInstance(bus.id)->disconnect();
}

TEST_CASE("Impedance feedback reads actual mode and torque PDO, never the software mode") {
    BusFixture bus(1,24);
    auto& master=bus.master;
    auto& slave=master.ecatBus->slaves[0];
    slave.input_var_num=5;
    slave.output_var_num=4;
    bus.descriptor(slave.input_vars[2],"velocity",9,4);
    bus.descriptor(slave.input_vars[3],"torque",13,2);
    bus.descriptor(slave.input_vars[4],"Mode of operation display",15,1);
    slave.input_vars[4].index=0x6061;
    bus.descriptor(slave.output_vars[2],"target_torque",9,2);
    bus.descriptor(slave.output_vars[3],"mode",11,1);
    master.setSlaveInputVarValue<uint16_t>(0,0,0x1027);
    master.setSlaveInputVarValue<int32_t>(0,2,200);
    master.setSlaveInputVarValue<int16_t>(0,3,-120);
    master.setSlaveInputVarValue<int8_t>(0,4,8);
    REQUIRE(master.notifyClients());
    rocos::HardwareConfig config;
    rocos::Drive drive;
    drive.id=0;
    drive.joint_name="joint_1";
    drive.inputs.status_word="status";
    drive.inputs.position_actual_value="position";
    drive.inputs.velocity_actual_value="velocity";
    drive.inputs.torque_actual_value="torque";
    drive.outputs.control_word="control";
    drive.outputs.target_position="target";
    drive.outputs.target_torque="target_torque";
    drive.outputs.mode_of_operation="mode";
    drive.transform.pos_per_unit=1000;
    drive.transform.vel_per_unit=1000;
    drive.transform.torque_per_unit=20;
    drive.limit.effort=50;
    config.drives.push_back(drive);
    {
        rocos::Hardware hardware(config,bus.id);
        REQUIRE(hardware.SetJointBinding({0})==rocos::Result::NoError);
        auto refresh=[&] {
            master.ecatBus->timestamp=std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
        };
        hardware.SetMode(10);
        refresh();
        rocos::TorqueControlFeedback feedback;
        REQUIRE(hardware.ReadTorqueControlFeedback(feedback)==rocos::Result::NoError);
        CHECK(feedback.modes[0]==8);
        CHECK(feedback.status[0]==0x1027);
        CHECK(feedback.sample.torque(0)==doctest::Approx(-6));
        CHECK(feedback.sample.velocity(0)==doctest::Approx(.2));
        const auto limits=hardware.GetTorqueControlLimits();
        REQUIRE(limits.size()==1);
        CHECK(limits[0].effort==50);
        master.setSlaveInputVarValue<int8_t>(0,4,10);
        refresh();
        REQUIRE(hardware.ReadTorqueControlFeedback(feedback)==rocos::Result::NoError);
        CHECK(feedback.modes[0]==10);
    }
    rocos::EcatConfig::getInstance(bus.id)->disconnect();
}
