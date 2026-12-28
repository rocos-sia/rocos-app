#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN

#include "src/app_config.hpp"
#include "test/doctest.h"

#include <cstdlib>
#include <fstream>

namespace {
namespace fs = std::filesystem;

struct ConfigFixture {
    fs::path directory;
    fs::path original_directory = fs::current_path();

    ConfigFixture() {
        char pattern[] = "/tmp/rocos-app-config-XXXXXX";
        const char* path = mkdtemp(pattern);
        REQUIRE(path != nullptr);
        directory = path;
    }

    ~ConfigFixture() {
        fs::current_path(original_directory);
        fs::remove_all(directory);
    }

    rocos::AppConfig load(const std::string& text) {
        const auto file = directory / "config.yaml";
        std::ofstream(file) << text;
        return rocos::AppConfig::load(file.string());
    }

    void write(const fs::path& path, const YAML::Node& node) {
        fs::create_directories(path.parent_path());
        std::ofstream(path) << node;
    }

    fs::path composed() {
        const auto source = fs::path(ROCOS_TEST_CONFIG_FILE).parent_path();
        auto app = YAML::LoadFile((source / "app.yaml").string());
        app["robot_config"] = "robots/talon/robot.yaml";
        app["device_config"] = "devices/talon_001/device.yaml";
        app["user_config"] = "overrides/user.yaml";
        app["scripts"] = source.string() + "/scripts";
        app["web_root"] = (source.parent_path() / "web").string();
        app["logging"]["directory"] = "logs";
        app["tool_library"] = "library";
        write(directory / "app.yaml", app);
        auto robot = YAML::LoadFile((source / "robots/talon/robot.yaml").string());
        robot["urdf"] = (source / "robots/talon/robot.urdf").string();
        write(directory / "robots/talon/robot.yaml", robot);
        write(directory / "robots/talon/hardware.yaml", YAML::LoadFile((source / "robots/talon/hardware.yaml").string()));
        auto master = YAML::LoadFile((source / "robots/talon/ecm.yaml").string());
        master["master"]["eni"] = (source / "robots/talon/eni7.xml").string();
        master["master"]["license"] = "test-license";
        master["master"]["sp"] = YAML::Node(YAML::NodeType::Null);
        write(directory / "robots/talon/ecm.yaml", master);
        write(directory / "devices/talon_001/device.yaml", YAML::LoadFile((source / "devices/talon_001/device.yaml").string()));
        write(directory / "overrides/user.yaml", YAML::Load("{}"));
        return directory / "app.yaml";
    }

    void overrideWith(const std::string& yaml) {
        std::ofstream(directory / "overrides/user.yaml") << yaml;
    }
};
}  // namespace

TEST_CASE_FIXTURE(ConfigFixture, "AppConfig loads startup parameters and resolves paths beside YAML") {
    fs::create_directory(directory / "unrelated-cwd");
    fs::current_path(directory / "unrelated-cwd");
    const auto config = load(R"(
http_host: 127.0.0.1
http_port: 12345
http_control_ttl_seconds: 30
robot:
  hardware_config: hardware/driver.yaml
  ecat_id: 2
  urdf: models/robot.urdf
  base_link: base
  tip_link: tool
  joint_binding: bindings.yaml
  payload: load.yaml
  frames: tools/calibration.yaml
  id: robot_A
  tool_library: ../tool-library
scripts: lua
web_root: ../web
)");
    CHECK(config.http_host == "127.0.0.1");
    CHECK(config.http_port == 12345);
    CHECK(config.http_control_ttl_seconds == 30);
    CHECK(config.robot.ecat_id == 2);
    CHECK(config.robot.base_link == "base");
    CHECK(config.robot.tip_link == "tool");
    CHECK(config.robot.hardware_config == (directory / "hardware/driver.yaml").string());
    CHECK(config.robot.urdf == (directory / "models/robot.urdf").string());
    CHECK(config.robot.joint_binding == (directory / "bindings.yaml").string());
    CHECK(config.robot.payload == (directory / "load.yaml").string());
    CHECK(config.robot.frames == (directory / "tools/calibration.yaml").string());
    CHECK(config.robot.id == "robot_A");
    CHECK(config.robot.tool_library == (directory.parent_path() / "tool-library").string());
    CHECK(config.scripts == (directory / "lua").string());
    CHECK(config.web_root == (directory.parent_path() / "web").string());
    CHECK(fs::current_path() == directory / "unrelated-cwd");
}

TEST_CASE_FIXTURE(ConfigFixture, "AppConfig supports absolute resource paths and relative config paths") {
    fs::current_path(directory);
    const auto config = load("robot:\n  urdf: /opt/robot/model.urdf\nscripts: /opt/robot/scripts\n");
    CHECK(config.robot.urdf == "/opt/robot/model.urdf");
    CHECK(config.scripts == "/opt/robot/scripts");
    const auto relative = rocos::AppConfig::load("config.yaml");
    CHECK(relative.robot.hardware_config == (directory / "hardware_talon_config.yaml").string());
    CHECK(relative.robot.urdf == config.robot.urdf);
    CHECK(relative.http_port == 8080);
    CHECK(relative.http_control_ttl_seconds == 300);
}

TEST_CASE_FIXTURE(ConfigFixture, "AppConfig rejects missing malformed and invalid settings") {
    CHECK_THROWS(rocos::AppConfig::load((directory / "missing.yaml").string()));
    for (const auto* yaml :
         {"", "[]", "http_port: [", "http_port: invalid", "http_port: 0", "http_port: 65536", "http_host: ''",
          "http_control_ttl_seconds: 0", "http_control_ttl_seconds: -1", "robot: []", "robot:\n  ecat_id: -1",
          "robot:\n  urdf: ''", "robot:\n  base_link: ''", "scripts: ''"}) {
        CAPTURE(yaml);
        CHECK_THROWS(load(yaml));
    }
}

TEST_CASE("Repository startup config points to existing source resources") {
    const auto config = rocos::AppConfig::load(ROCOS_TEST_CONFIG_FILE);
    CHECK(std::filesystem::is_regular_file(config.robot.hardware_config));
    CHECK(std::filesystem::is_regular_file(config.robot.urdf));
    CHECK(config.robot.joint_binding.empty());
    REQUIRE(config.robot.hardware.has_value());
    CHECK(config.robot.hardware->drives.size() == 7);
    CHECK(config.robot.composed_configuration);
    CHECK_NOTHROW(config.validateResources());
    CHECK(std::filesystem::is_directory(config.scripts));
    CHECK(std::filesystem::is_directory(config.web_root));
}

TEST_CASE_FIXTURE(ConfigFixture, "Logging and diagnostics resolve paths and validate independent limits") {
    auto config = load(R"(
logging:
  directory: diagnostic-logs
  file_level: trace
  console_level: critical
  max_file_size_mib: 2
  max_files: 3
  flush_interval_ms: 20
diagnostics:
  host: 127.0.0.1
  port: 8099
  max_sse_clients: 2
  max_downloads: 1
)");
    CHECK(config.logging.directory == (directory / "diagnostic-logs").string());
    CHECK(config.logging.file_level == rocos::LogLevel::Trace);
    CHECK(config.logging.console_level == rocos::LogLevel::Critical);
    CHECK(config.logging.max_file_size == 2 * 1024 * 1024);
    CHECK(config.logging.max_files == 3);
    CHECK(config.diagnostics.port == 8099);
    CHECK(config.diagnostics.max_sse_clients == 2);
    for (auto yaml : {"logging: []", "logging: {directory: ''}", "logging: {file_level: error}",
                      "logging: {console_level: unknown}", "logging: {max_file_size_mib: -1}",
                      "logging: {max_files: 0}", "logging: {flush_interval_ms: 0}", "diagnostics: []",
                      "diagnostics: {port: 8080}", "diagnostics: {port: 0}", "diagnostics: {max_sse_clients: 0}",
                      "diagnostics: {max_downloads: 17}"}) {
        CAPTURE(yaml);
        CHECK_THROWS(load(yaml));
    }
}

TEST_CASE_FIXTURE(ConfigFixture, "Composed paths follow each declaring file and selectors precede reads") {
    const auto entry = composed();
    // 基础选择器故意无效，由 user 替换后不得尝试读取旧路径。
    auto app = YAML::LoadFile(entry.string());
    app["robot_config"] = "missing/robot.yaml";
    write(entry, app);
    overrideWith(R"(
software:
  robot_config: ../robots/talon/robot.yaml
  logging: {directory: local-logs}
  http_port: 18080
robot:
  master: {log: ethercat/master, duration: 0, ctloff: false}
)");
    fs::current_path("/tmp");
    const auto config = rocos::AppConfig::load(entry.string());
    CHECK(config.robot.hardware_config == (directory / "robots/talon/hardware.yaml").string());
    CHECK(config.logging.directory == (directory / "overrides/local-logs").string());
    CHECK(config.http_port == 18080);
    CHECK(config.effective["robot"]["master"]["log"].as<std::string>() == (directory / "overrides/ethercat/master").string());
    CHECK(config.effective["robot"]["master"]["duration"].as<int>() == 0);
    CHECK_FALSE(config.effective["robot"]["master"]["ctloff"].as<bool>());
    CHECK(config.effective["software"]["logging"]["max_files"].as<int>() == 20);
    CHECK(config.robot.initial_payload->first == 0);
    CHECK(config.effective["tool"].IsNull());
    CHECK_NOTHROW(config.validateResources());
}

TEST_CASE_FIXTURE(ConfigFixture, "Strict schema rejects typo duplicate null and identity overrides") {
    const auto entry = composed();
    for (const auto* yaml : {
        "software: {http_port: 8081, http_port: 8083}",
        "software: {http_ports: 8081}", "software: {user_config: other.yaml}",
        "software: {http_port: null}", "software: {logging: null}",
        "robot: {name: another}", "robot: {master: {cycle: 0}}",
        "robot: {master: {state: ready}}", "robot: {master: {dcmmode: 1}}",
        "robot: {master: {auxclk: 0}}", "robot: {master: {flash: 65535}}",
        "robot: {master: {id: 1}}", "robot: {master: {sp: 0}}",
        "robot: {binding: []}", "device: {id: another}",
        "device: {calibration: {payload: {mass: 0}}}",
        "device: {tool_install: {parent_link: link_7, position: [0,0,0], orientation: [0,0,0,1]}}",
        "tool: {tcp: {position: [0,0,0]}}", "snapshot: {}"
    }) {
        CAPTURE(yaml);
        overrideWith(yaml);
        CHECK_THROWS(rocos::AppConfig::load(entry.string()));
    }
}

TEST_CASE_FIXTURE(ConfigFixture, "Hardware arrays replace entirely and bindings never fall back to order") {
    const auto entry = composed();
    overrideWith("robot: {hardware: [{type: driver, id: 0, joint_name: joint_1}]}\n");
    auto config = rocos::AppConfig::load(entry.string());
    CHECK(config.robot.hardware->drives.size() == 1);
    CHECK(config.effective["robot"]["hardware"].size() == 1);
    CHECK_THROWS(config.validateResources());
    auto hardware = YAML::LoadFile((directory / "robots/talon/hardware.yaml").string());
    hardware["hardware"][0]["joint_name"] = "nonexistent_joint";
    YAML::Node patch;
    patch["robot"]["hardware"] = hardware["hardware"];
    write(directory / "overrides/user.yaml", patch);
    config = rocos::AppConfig::load(entry.string());
    CHECK_THROWS(config.validateResources());
    hardware["hardware"][0]["joint_name"] = hardware["hardware"][1]["joint_name"].as<std::string>();
    patch["robot"]["hardware"] = hardware["hardware"];
    write(directory / "overrides/user.yaml", patch);
    CHECK_THROWS(rocos::AppConfig::load(entry.string()));
}

TEST_CASE_FIXTURE(ConfigFixture, "Device zero calibration replaces nominal counts with contextual user override") {
    const auto entry = composed();
    auto hardware = YAML::LoadFile((directory / "robots/talon/hardware.yaml").string());
    const auto name = hardware["hardware"][0]["joint_name"].as<std::string>();
    hardware["hardware"][0]["transform"]["offset_pos_cnt"] = 300;
    write(directory / "robots/talon/hardware.yaml", hardware);
    auto record = YAML::Load("schema_version: 1\ncontext: {device_id: talon_001, robot: {name: talon, package_version: 1.0.0}}\n");
    record["joints"][name]["offset_pos_cnt"] = 100;
    write(directory / "overrides/measured/zero.yaml", record);
    YAML::Node patch;
    patch["device"]["calibration_files"]["joint_zero"] = "measured/zero.yaml";
    patch["device"]["calibration"]["joint_zero"][name]["offset_pos_cnt"] = 0;
    write(directory / "overrides/user.yaml", patch);
    const auto config = rocos::AppConfig::load(entry.string());
    CHECK(config.robot.hardware->drives[0].transform.offset_pos_cnt == 0);
    CHECK(config.effective["device"]["calibration"]["joint_zero"][name]["offset_pos_cnt"].as<int>() == 0);
    CHECK(YAML::LoadFile((directory / "overrides/measured/zero.yaml").string())["joints"][name]["offset_pos_cnt"].as<int>() == 100);
    record["context"]["device_id"] = "another_device";
    write(directory / "overrides/measured/zero.yaml", record);
    CHECK_THROWS(rocos::AppConfig::load(entry.string()));
}

TEST_CASE_FIXTURE(ConfigFixture, "Main-chain mimic binding follows the hardware joint names") {
    const auto entry = composed();
    auto robot = YAML::LoadFile((directory / "robots/talon/robot.yaml").string());
    std::ifstream input(robot["urdf"].as<std::string>());
    std::string xml((std::istreambuf_iterator<char>(input)), {});
    const auto joint = xml.find("<joint name=\"joint_2\"");
    REQUIRE(joint != std::string::npos);
    xml.insert(xml.find('>', joint) + 1, "<mimic joint=\"joint_1\" multiplier=\"-1\"/>");
    const auto model_file = directory / "mimic.urdf";
    std::ofstream(model_file) << xml;
    robot["urdf"] = model_file.string();
    write(directory / "robots/talon/robot.yaml", robot);
    SUBCASE("Driven mimic remains bound") {}
    SUBCASE("Passive mimic needs no hardware entry") {
        auto hardware = YAML::LoadFile((directory / "robots/talon/hardware.yaml").string());
        YAML::Node drives(YAML::NodeType::Sequence);
        for (const auto& drive : hardware["hardware"])
            if (drive["joint_name"].as<std::string>() != "joint_2") drives.push_back(drive);
        hardware["hardware"] = drives;
        write(directory / "robots/talon/hardware.yaml", hardware);
    }
    const auto config = rocos::AppConfig::load(entry.string());
    CHECK_NOTHROW(config.validateResources());
}

TEST_CASE_FIXTURE(ConfigFixture, "Exports preserve inputs and redact license only in effective snapshot") {
    const auto entry = composed();
    auto config = rocos::AppConfig::load(entry.string());
    config.http_port = 12349;  // 模拟显式 CLI 覆盖。
    const auto output = directory / "export";
    config.exportConfiguration(output.string());
    const auto snapshot = YAML::LoadFile((output / "effective.yaml").string());
    CHECK(snapshot["software"]["http_port"].as<int>() == 12349);
    CHECK(snapshot["robot"]["master"]["license"].as<std::string>() == "<redacted>");
    CHECK(snapshot["robot"]["hardware"].size() == 7);
    CHECK(snapshot["snapshot"]["source_files"].size() == 6);
    CHECK(snapshot["snapshot"]["user_override_fields"].size() == 0);
    CHECK_FALSE(snapshot["robot"]["master"]["master"].IsDefined());
    const auto native = YAML::LoadFile((output / "ecm.yaml").string());
    CHECK(native["master"]["license"].as<std::string>() == "test-license");
    const auto legacy = YAML::LoadFile((output / "ecm-legacy.yaml").string());
    CHECK(legacy["dcmmode"].as<int>() == 1);
    CHECK(legacy["mode"].as<int>() == 1);
    CHECK_FALSE(legacy["sp"].IsDefined());
    CHECK_FALSE(legacy["flash"].IsDefined());
    CHECK((fs::status(output / "effective.yaml").permissions() & fs::perms::owner_write) == fs::perms::none);
    CHECK((fs::status(output / "ecm-legacy.yaml").permissions() & fs::perms::others_read) == fs::perms::none);
    CHECK_THROWS(config.exportConfiguration((directory / "robots/talon").string()));
    CHECK_THROWS(config.writeSnapshot(entry.string()));
    std::ofstream(directory / "model.xml") << "opaque resource";
    config.robot.urdf = (directory / "model.xml").string();
    CHECK_THROWS(config.writeSnapshot(config.robot.urdf));
    CHECK(YAML::LoadFile((directory / "robots/talon/ecm.yaml").string())["master"]["license"].as<std::string>() == "test-license");
}

TEST_CASE_FIXTURE(ConfigFixture, "Tool installation and measured local TCP compose once without legacy frames") {
    const auto entry = composed();
    const auto source = fs::path(ROCOS_TEST_CONFIG_FILE).parent_path();
    auto patch = YAML::Load(R"(
device:
  tool_install: {parent_link: link_7, position: [0.1, 0, 0], orientation: [0, 0, 0.7071067811865476, 0.7071067811865476]}
  calibration_files: {payload: results/payload.yaml, tool_tcp: results/tcp.yaml}
  calibration: {payload: {mass: 0}}
tool:
  tcp: {position: [0, 0, 0.5]}
)");
    patch["device"]["tool_config"] = (source / "tools/demo_gripper/tool.yaml").string();
    write(directory / "overrides/user.yaml", patch);
    auto record = YAML::Load(R"(
schema_version: 1
context:
  device_id: talon_001
  robot: {name: talon, package_version: 1.0.0}
  tool: {name: demo_gripper, package_version: 1.0.0}
)");
    record["context"]["tool_install"] = patch["device"]["tool_install"];
    auto payload = YAML::Clone(record);
    payload["mass"] = 1.5;
    payload["com"] = YAML::Load("[0, 0, 0.02]");
    write(directory / "overrides/results/payload.yaml", payload);
    record["tcp"] = YAML::Load("{position: [0.2, 0, 0], orientation: [0, 0, 0, 1]}");
    write(directory / "overrides/results/tcp.yaml", record);
    const auto config = rocos::AppConfig::load(entry.string());
    REQUIRE(config.robot.tool.has_value());
    CHECK(config.robot.initial_payload->first == 0);
    CHECK(config.robot.payload_overridden);
    CHECK(config.robot.payload_metadata["context"]["device_id"].as<std::string>() == "talon_001");
    CHECK(fs::path(config.effective["tool"]["model"]["urdf"].as<std::string>()).is_absolute());
    CHECK(config.robot.tool->tcp.p.x() == doctest::Approx(0.2));
    CHECK(config.robot.tool->tcp.p.z() == doctest::Approx(0));
    // 旧 frames 即使存在也不是新启动的覆盖来源。
    std::ofstream(config.robot.frames) << "invalid legacy frames";
    rocos::FrameRegistry frames(config.robot.frames, config.robot.tool_library, config.robot.id);
    frames.initializePackage(*config.robot.tool);
    const auto snapshot = frames.snapshot();
    CHECK(snapshot->active_tool == "demo_gripper");
    CHECK(snapshot->tools.at("demo_gripper").p.x() == doctest::Approx(0.1));
    CHECK(snapshot->tools.at("demo_gripper").p.y() == doctest::Approx(0.2));
    CHECK(rocos::Equal(snapshot->tools.at("demo_gripper"), config.robot.tool->mount * config.robot.tool->tcp, 1e-12));
    record["context"]["tool_install"]["position"] = YAML::Load("[0,0,0]");
    write(directory / "overrides/results/tcp.yaml", record);
    CHECK_THROWS(rocos::AppConfig::load(entry.string()));
}

TEST_CASE_FIXTURE(ConfigFixture, "IgH normalizes only the selected backend and retains PDO structure on export") {
    const auto entry = composed();
    auto master = YAML::Load(R"(
version: 2
master: {id: 0, cycle: 1000, state: safeop, dc: 'off'}
slaves:
  - id: 0
    name: test_slave
    rx_pdos:
      - index: 0x1600
        entries: [{name: Control word, index: 0x6040, sub_index: 0, bit_length: 16}]
    tx_pdos:
      - index: 0x1a00
        entries: [{name: Status word, index: 0x6041, sub_index: 0, bit_length: 16}]
    init_commands: [{index: 0x6060, sub_index: 0, type: int8, value: -1}]
)");
    write(directory / "overrides/igh.yaml", master);
    fs::remove(directory / "robots/talon/ecm.yaml");
    overrideWith("robot: {master_type: igh, master_config: igh.yaml, master: {duration: 0, verbose: warnings}}\n");
    const auto config = rocos::AppConfig::load(entry.string());
    CHECK(config.robot.master_state == "safeop");
    CHECK(config.effective["robot"]["master"]["slaves"].size() == 1);
    CHECK(config.effective["robot"]["master"]["state_timeout_ms"].as<int>() == 60000);
    CHECK_FALSE(config.effective["robot"]["master"]["eni"].IsDefined());
    config.exportConfiguration((directory / "export").string());
    const auto exported = YAML::LoadFile((directory / "export/igh.yaml").string());
    CHECK(exported["version"].as<int>() == 2);
    CHECK(exported["slaves"][0]["init_commands"][0]["value"].as<int>() == -1);
    CHECK_FALSE(exported["master"]["slaves"].IsDefined());
    for (const int bits : {1, 7, 9, 15, 255}) {
        master["slaves"][0]["rx_pdos"][0]["entries"][0]["bit_length"] = bits;
        write(directory / "overrides/igh.yaml", master);
        CHECK_THROWS_AS(rocos::AppConfig::load(entry.string()), std::invalid_argument);
    }
    for (const int bits : {8, 16, 32, 64, 248}) {
        master["slaves"][0]["rx_pdos"][0]["entries"][0]["bit_length"] = bits;
        write(directory / "overrides/igh.yaml", master);
        CHECK_NOTHROW(rocos::AppConfig::load(entry.string()));
    }
    master["slaves"][0]["rx_pdos"][0]["entries"][0]["bit_length"] = 16;
    master["slaves"][0]["init_commands"][0]["value"] = 128;
    write(directory / "overrides/igh.yaml", master);
    CHECK_THROWS(rocos::AppConfig::load(entry.string()));
    master["slaves"][0]["init_commands"][0]["type"] = "uint64";
    master["slaves"][0]["init_commands"][0]["value"] = -1;
    write(directory / "overrides/igh.yaml", master);
    CHECK_THROWS(rocos::AppConfig::load(entry.string()));
}

TEST_CASE_FIXTURE(ConfigFixture, "MuJoCo connection needs no EtherCAT master resources") {
    const auto entry = composed();
    fs::remove(directory / "robots/talon/ecm.yaml");
    write(directory / "overrides/master.yaml", YAML::Load("master: {id: 2, cycle: 2000, state: op}"));
    const std::string selection = "robot: {ecat_id: 2, master_type: mujoco, master_config: master.yaml";
    overrideWith(selection + "}\n");
    const auto config = rocos::AppConfig::load(entry.string());
    CHECK(config.robot.ecat_id == 2);
    CHECK(config.robot.master_cycle_us == 2000);
    CHECK(config.robot.master_state == "op");
    CHECK_FALSE(config.effective["robot"]["master"]["eni"].IsDefined());
    CHECK_FALSE(config.effective["snapshot"]["internal_defaults"].IsDefined());
    CHECK_NOTHROW(config.validateResources());
    config.exportConfiguration((directory / "export").string());
    const auto exported = YAML::LoadFile((directory / "export/mujoco.yaml").string());
    CHECK(exported["master"]["cycle"].as<int>() == 2000);
    CHECK(exported["master"].size() == 3);
    CHECK_FALSE(fs::exists(directory / "export/ecm-legacy.yaml"));
    for (const auto* invalid : {"id: 0", "cycle: 0", "cycle: 2147484", "state: safeop", "eni: unused.xml"}) {
        CAPTURE(invalid);
        overrideWith(selection + ", master: {" + invalid + "}}\n");
        CHECK_THROWS(rocos::AppConfig::load(entry.string()));
    }
}

TEST_CASE_FIXTURE(ConfigFixture, "Repository RCM simulation config binds all driven joints") {
    const auto source = fs::path(ROCOS_TEST_CONFIG_FILE).parent_path();
    auto entry = YAML::LoadFile((source / "app_rcm.yaml").string());
    const auto resources = fs::exists(source / "robots/rcm/robot.yaml")
                               ? source : fs::path(ROCOS_RESOURCES_CONFIG_DIR);
    for (const char* key : {"robot_config", "device_config"}) {
        const auto path = resources / entry[key].as<std::string>();
        REQUIRE_MESSAGE(fs::is_regular_file(path), "Missing RCM fixture: " << path
                        << ". Set ROCOS_RESOURCES_CONFIG_DIR to rocos-resources/config");
        entry[key] = path.string();
    }
    for (const char* key : {"user_config", "scripts", "web_root", "tool_library"})
        entry[key] = (source / entry[key].as<std::string>()).string();
    write(directory / "app_rcm.yaml", entry);
    const auto config = rocos::AppConfig::load((directory / "app_rcm.yaml").string());
    CHECK(config.robot.base_link == "base_link");
    CHECK(config.robot.tip_link == "Link_9");
    REQUIRE(config.robot.hardware.has_value());
    CHECK(config.robot.hardware->drives.size() == 8);
    CHECK_NOTHROW(config.validateResources());
    const auto simulator = YAML::LoadFile((resources / "robots/rcm/mjcf/mujoco.yaml").string());
    CHECK(config.robot.ecat_id == simulator["ecat_id"].as<int>());
    CHECK(config.robot.master_cycle_us == simulator["cycle_time_us"].as<double>());
}

TEST_CASE_FIXTURE(ConfigFixture, "ECM v2 command deadline is validated and exported") {
    const auto entry = composed();
    auto master = YAML::LoadFile((directory / "robots/talon/ecm.yaml").string());
    master["master"].remove("command_timeout_ms");
    write(directory / "robots/talon/ecm.yaml", master);
    CHECK(
        rocos::AppConfig::load(entry.string()).effective["robot"]["master"]["command_timeout_ms"].as<int>() ==
        1000);
    overrideWith("robot: {master: {command_timeout_ms: 2500}}\n");
    const auto config = rocos::AppConfig::load(entry.string());
    config.exportConfiguration((directory / "export").string());
    const auto exported = YAML::LoadFile((directory / "export/ecm.yaml").string());
    CHECK(exported["master"]["command_timeout_ms"].as<int>() == 2500);
    const auto legacy = YAML::LoadFile((directory / "export/ecm-legacy.yaml").string());
    CHECK(legacy["command_timeout_ms"].as<int>() == 2500);
    for (const int value : {0, -1, 60001}) {
        overrideWith("robot: {master: {command_timeout_ms: " + std::to_string(value) + "}}\n");
        CHECK_THROWS(rocos::AppConfig::load(entry.string()));
    }
}

TEST_CASE_FIXTURE(ConfigFixture, "Servo defaults and robot overrides round trip in effective configuration") {
    const auto entry = composed();
    auto config = rocos::AppConfig::load(entry.string());
    CHECK(config.robot.servo.lowpass_enabled);
    CHECK(config.robot.servo.rate_limit_enabled);
    CHECK(config.robot.servo.communication_guard_enabled);
    CHECK(config.effective["robot"]["servo"]["cutoff_hz"].as<double>() == 100);
    overrideWith("robot:\n  servo:\n    cutoff_hz: 40\n    max_missing_cycles: 12\n    low_quality_cycles: 50\n    minimum_success_rate: 0.95\n");
    config = rocos::AppConfig::load(entry.string());
    CHECK(config.robot.servo.cutoff_hz == 40);
    CHECK(config.robot.servo.max_missing_cycles == 12);
    CHECK(config.robot.servo.low_quality_cycles == 50);
    CHECK(config.robot.servo.minimum_success_rate == .95);
    const auto exported = directory / "export-servo";
    config.exportConfiguration(exported.string());
    const auto snapshot = YAML::LoadFile((exported / "effective.yaml").string());
    const auto restored = rocos::LoadServoSettings(snapshot["robot"]["servo"]);
    CHECK(restored.cutoff_hz == 40);
    CHECK(restored.max_missing_cycles == 12);
}

TEST_CASE("Servo configuration rejects unknown, nonfinite and unsafe range settings") {
    for (const auto* yaml : {"cutoff_hz: .nan", "cutoff_hz: 0", "minimum_success_rate: 1.1",
                            "max_missing_cycles: -1", "low_quality_cycles: 0", "typo: true"}) {
        CHECK_THROWS(rocos::LoadServoSettings(YAML::Load(yaml)));
    }
}

TEST_CASE_FIXTURE(ConfigFixture, "Hardware transform defaults survive normalization and export") {
    const auto app = composed();
    auto yaml = YAML::LoadFile((directory / "robots/talon/hardware.yaml").string());
    auto transform = yaml["hardware"][0]["transform"];
    transform["pos_per_unit"] = -123.0;
    transform.remove("vel_per_unit");
    transform.remove("torque_per_unit");
    transform.remove("load_torque_per_unit");
    double velocity = -123.0;
    SUBCASE("Velocity inherits position") {}
    SUBCASE("Explicit velocity is retained") {
        transform["vel_per_unit"] = 42.0;
        velocity = 42.0;
    }
    write(directory / "robots/talon/hardware.yaml", yaml);
    const auto config = rocos::AppConfig::load(app.string());
    const auto& t = config.robot.hardware->drives[0].transform;
    CHECK(t.pos_per_unit == -123.0);
    CHECK(t.vel_per_unit == velocity);
    CHECK(t.torque_per_unit == 1.0);
    CHECK(t.load_torque_per_unit == 1.0);
    config.exportConfiguration((directory / "export").string());
    const auto snapshot = YAML::LoadFile((directory / "export/effective.yaml").string());
    const auto exported = snapshot["robot"]["hardware"][0]["transform"];
    CHECK(exported["vel_per_unit"].as<double>() == velocity);
    CHECK(exported["load_torque_per_unit"].as<double>() == 1.0);
    CHECK_FALSE(exported["cnt_per_unit"].IsDefined());
}

TEST_CASE_FIXTURE(ConfigFixture, "Hardware torque sensor calibration is optional and survives export") {
    const auto app = composed();
    const auto hardware = directory / "robots/talon/hardware.yaml";
    auto yaml = YAML::LoadFile(hardware.string());
    auto transform = yaml["hardware"][0]["transform"];
    SUBCASE("Absent calibration stays absent") {
        const auto config = rocos::AppConfig::load(app.string());
        CHECK_FALSE(config.robot.hardware->drives[0].transform.sensor_torque.has_value());
        CHECK_FALSE(config.effective["robot"]["hardware"][0]["transform"]["sensor_torque"].IsDefined());
    }
    SUBCASE("Zero offset and signed scale are accepted and exported") {
        transform["sensor_torque"] = YAML::Load("{offset_mv: 0, nm_per_mv: -0.0480186}");
        write(hardware, yaml);
        const auto config = rocos::AppConfig::load(app.string());
        const auto& calibration = config.robot.hardware->drives[0].transform.sensor_torque;
        REQUIRE(calibration.has_value());
        CHECK(calibration->offset_mv == 0.0);
        CHECK(calibration->nm_per_mv == -0.0480186);
        const auto output = directory / "export-sensor";
        config.exportConfiguration(output.string());
        const auto snapshot = YAML::LoadFile((output / "effective.yaml").string());
        const auto sensor = snapshot["robot"]["hardware"][0]["transform"]["sensor_torque"];
        CHECK(sensor["offset_mv"].as<double>() == 0.0);
        CHECK(sensor["nm_per_mv"].as<double>() == -0.0480186);
    }
    SUBCASE("Invalid calibration is rejected") {
        for (const auto* value : {"null", "{offset_mv: 2496}", "{nm_per_mv: -0.05}",
                                 "{offset_mv: 2496, nm_per_mv: 0}", "{offset_mv: .nan, nm_per_mv: -0.05}",
                                 "{offset_mv: 2496, nm_per_mv: .inf}", "{offset_mv: 2496, nm_per_mv: -0.05, typo: 1}",
                                 "{offset_mv: 2496, mv_per_nm: -20}",
                                 "{offset_mv: 2496, nm_per_mv: -0.05, mv_per_nm: -20}"}) {
            INFO(value);
            transform["sensor_torque"] = YAML::Load(value);
            write(hardware, yaml);
            CHECK_THROWS(rocos::AppConfig::load(app.string()));
            CHECK_THROWS(rocos::Hardware::LoadConfigFromNode(yaml));
        }
    }
}

TEST_CASE_FIXTURE(ConfigFixture, "Hardware transform rejects invalid scales in composed configuration") {
    const auto app = composed();
    auto yaml = YAML::LoadFile((directory / "robots/talon/hardware.yaml").string());
    const auto original = YAML::Clone(yaml["hardware"][0]["transform"]);
    for (const auto* key : {"vel_per_unit", "load_torque_per_unit"}) {
        for (const auto* value : {"0", ".nan", ".inf"}) {
            INFO(key, " = ", value);
            yaml["hardware"][0]["transform"] = YAML::Clone(original);
            yaml["hardware"][0]["transform"][key] = YAML::Load(value);
            write(directory / "robots/talon/hardware.yaml", yaml);
            CHECK_THROWS(rocos::AppConfig::load(app.string()));
        }
    }
}

TEST_CASE_FIXTURE(ConfigFixture, "Velocity feedforward is optional and explicit per drive") {
    const auto app = composed();
    const auto path = directory / "robots/talon/hardware.yaml";
    auto yaml = YAML::LoadFile(path.string());
    auto joint = yaml["hardware"][0];
    SUBCASE("Absent switch means off") {
        const auto config = rocos::AppConfig::load(app.string());
        CHECK_FALSE(config.robot.hardware->drives[0].velocity_feedforward);
        CHECK(config.robot.hardware->drives[0].outputs.velocity_offset.empty());
    }
    SUBCASE("Only explicitly enabled drive gets feedforward") {
        joint["velocity_feedforward"] = true;
        joint["outputs"]["velocity_offset"] = "Velocity Offset";
        write(path, yaml);
        const auto config = rocos::AppConfig::load(app.string());
        CHECK(config.robot.hardware->drives[0].velocity_feedforward);
        CHECK(config.robot.hardware->drives[0].outputs.velocity_offset == "Velocity Offset");
        CHECK_FALSE(config.robot.hardware->drives[1].velocity_feedforward);
    }
    SUBCASE("Enabled without offset mapping is rejected") {
        joint["velocity_feedforward"] = true;
        write(path, yaml);
        CHECK_THROWS(rocos::AppConfig::load(app.string()));
    }
}

TEST_CASE_FIXTURE(ConfigFixture, "Optional impedance model configuration follows declaring YAML") {
    const auto app = composed();
    SUBCASE("Missing config permits position mode") {
        const auto config=rocos::AppConfig::load(app.string());
        CHECK(config.robot.impedance_config.empty());
    }
    SUBCASE("Relative user override") {
        overrideWith("robot: {impedance_config: identified/controller.yaml}\n");
        const auto config=rocos::AppConfig::load(app.string());
        CHECK(config.robot.impedance_config==(directory/"overrides/identified/controller.yaml").string());
    }
    SUBCASE("Relative manifest path") {
        auto path=directory/"robots/talon/robot.yaml";
        auto model=YAML::LoadFile(path.string());
        model["impedance_config"]="identification/impedance.yaml";
        write(path,model);
        const auto config=rocos::AppConfig::load(app.string());
        CHECK(config.robot.impedance_config==(directory/"robots/talon/identification/impedance.yaml").string());
    }
}
