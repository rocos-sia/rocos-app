// Copyright 2026, Yang Luo"
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.
//
// @Author
// Yang Luo, PHD
// Shenyang Institute of Automation, Chinese Academy of Sciences.
// email: luoyang@sia.cn

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN

#include <cmath>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include "examples/dynamics_id/identified_joint_impedance.hpp"
#include <limits>
#include <string>
#include <variant>
#include <vector>

#include <test/doctest.h>

#include "src/joint_impedance_controller.hpp"
#include "src/log_manager.hpp"
#include <thread>
#include <chrono>

// ==========================================================================
// Fake 实现
// ==========================================================================

namespace {

class FakeHardware : public rocos::HardwareInterface {
public:
    rocos::JntState GetState() override { return enabled_ ? rocos::JntState::ENABLED : rocos::JntState::DISABLED; }

    rocos::JntState GetJointState(int32_t id) override { return enabled_ ? rocos::JntState::ENABLED : rocos::JntState::DISABLED; }

    ~FakeHardware() override {}

    rocos::JntArray fake_position_;
    rocos::JntArray fake_velocity_;
    rocos::JntArray last_set_torque_;
    int8_t last_set_mode_{8};
    int8_t actual_mode_{8};
    bool mode_confirmed_{true}, enabled_{true}, stopped_{false}, missing_feedback_{false}, frozen_{false};
    bool lose_enable_on_switch_{false}, wrong_binding_{false};
    uint64_t timestamp_{1000};
    uint32_t dt_us_{1000};
    rocos::JntArray holding_torque_, hold_target_;
    std::vector<std::string> events;
    int set_mode_count_{0};
    int set_torque_count_{0};
    int wait_for_signal_count_{0};

    // DriveInterface — batch
    rocos::JntArray GetPosition() override { return fake_position_; }
    rocos::JntArray GetVelocity() override { return fake_velocity_; }
    double torque_rate{1e12};
    rocos::OutputSnapshot GetOutputSnapshot() const override {
        return {{},last_set_torque_,last_set_mode_};
    }
    rocos::JntArray GetTorque() override { return holding_torque_; }
    rocos::JntArray GetCmdPosition() const override { return hold_target_; }
    uint32_t GetDt() const override { return dt_us_; }
    std::vector<int32_t> GetJointBinding() const override {
        return wrong_binding_ ? std::vector<int32_t>{1,0} : std::vector<int32_t>{0,1};
    }
    std::vector<rocos::TorqueControlLimits> GetTorqueControlLimits() const override {
        return std::vector<rocos::TorqueControlLimits>(2,{-2,2,3,50,torque_rate});
    }
    rocos::Result ReadTorqueControlFeedback(rocos::TorqueControlFeedback& f) override {
        if (missing_feedback_) return rocos::Result::ResourceUnavailable;
        f.sample.position=fake_position_;
        f.sample.velocity=fake_velocity_;
        f.sample.torque=holding_torque_;
        f.sample.source_time_us=timestamp_;
        f.modes={actual_mode_,actual_mode_};
        const uint16_t status=enabled_ ? (actual_mode_==10 && mode_confirmed_ ? 0x1027 : 0x27) : 0x40;
        f.status={status,status};
        return rocos::Result::NoError;
    }
    void RequestSafetyStop() noexcept override { stopped_=true; }
    bool SafetyStopRequested() const override { return stopped_; }
    std::vector<rocos::JointDerivativeLimits> GetJointDerivativeLimits() const override {
        return std::vector<rocos::JointDerivativeLimits>(fake_position_.rows(),{10,150,10,0,torque_rate,0});
    }
    rocos::JntArray GetLoadTorque() override { return {}; }
    void SetPosition(const rocos::JntArray&) override {}
    void SetVelocity(const rocos::JntArray&) override {}
    void SetTorque(const rocos::JntArray& tau) override {
        events.push_back("torque");
        last_set_torque_ = tau;
        ++set_torque_count_;
    }
    void SetMode(int8_t mode) override {
        events.push_back("mode");
        last_set_mode_ = mode;
        actual_mode_ = mode;
        if (lose_enable_on_switch_) enabled_=false;
        ++set_mode_count_;
    }
    void SetEnabled() override {}
    void SetDisabled() override {}

    // DriveInterface — single joint
    double GetJointPosition(int32_t) override { return 0.0; }
    double GetJointVelocity(int32_t) override { return 0.0; }
    double GetJointTorque(int32_t) override { return 0.0; }
    double GetJointLoadTorque(int32_t) override { return 0.0; }
    void SetJointPosition(int32_t, double) override {}
    void SetJointVelocity(int32_t, double) override {}
    void SetJointTorque(int32_t, double) override {}
    void SetJointMode(int32_t, int8_t) override {}
    void SetJointEnabled(int32_t) override {}
    void SetJointDisabled(int32_t) override {}
    std::string getJointName(int32_t) override { return ""; }

    // FTSensorInterface
    rocos::Wrench GetWrench() override { return rocos::Wrench::Zero(); }

    // IOInteface
    bool GetDigitalInput(int32_t, int32_t) override { return false; }
    void SetDigitalOutput(int32_t, int32_t, bool) override {}
    double GetAnalogInput(int32_t, int32_t) override { return 0.0; }
    void SetAnalogOutput(int32_t, int32_t, double) override {}

    // HardwareInterface
    bool Reset() override { return true; }
    void WaitForSignal() override { ++wait_for_signal_count_; if (!frozen_) timestamp_+=dt_us_; }
};

/// @brief FakeModel: IK 透传种子; ID 返回预设的重力力矩
class FakeModel : public rocos::ModelInterface {
public:
    FakeModel() { SetLimits(3, -10.0, 10.0, 10000.0, 10000.0); }

    bool ik_should_fail_{false};
    bool id_should_fail_{false};
    rocos::JntArray lower_limit_;
    rocos::JntArray upper_limit_;
    rocos::JntArray velocity_limit_;
    rocos::JntArray effort_limit_;

    rocos::Result GetJacobian(const rocos::JntArray &q, rocos::Jacobian &J_out) override {
        return rocos::Result::NoError;
    }

    double grav_torque_{5.0};   // 每个关节的模拟重力力矩 [Nm]

    rocos::Result ForwardKinematics(const rocos::JntArray&,
                                    rocos::Frame&) override {
        return rocos::Result::NoError;
    }

    rocos::Result InverseKinematics(const rocos::JntArray& q_in,
                                     const rocos::Frame&,
                                     rocos::JntArray& q_out) override {
        if (ik_should_fail_) return rocos::Result::IkCalcFail;
        q_out = q_in;
        return rocos::Result::NoError;
    }

    rocos::Result InverseDynamics(const rocos::JntArray&,
                                  const rocos::JntArray&,
                                  const rocos::JntArray&,
                                  const rocos::Wrenches&,
                                  rocos::JntArray& torques) override {
        if (id_should_fail_) return rocos::Result::IdCalcFail;
        for (unsigned int i = 0; i < torques.rows(); ++i) {
            torques(i) = grav_torque_;
        }
        return rocos::Result::NoError;
    }

    rocos::Result ForwardDynamics(const rocos::JntArray&,
                                  const rocos::JntArray&,
                                  const rocos::JntArray&,
                                  const rocos::Wrenches&,
                                  rocos::JntArray&) override {
        return rocos::Result::NoError;
    }

    int GetJointNum() const override { return static_cast<int>(lower_limit_.rows()); }
    std::vector<std::string> GetJointNames() const override { return {"joint_1","joint_2"}; }

    const rocos::JntArray& GetPosLowerLimit() const override { return lower_limit_; }
    const rocos::JntArray& GetPosUpperLimit() const override { return upper_limit_; }
    const rocos::JntArray& GetVelocityLimit() const override { return velocity_limit_; }
    const rocos::JntArray& GetEffortLimit() const override { return effort_limit_; }

    void SetLimits(unsigned int n, double lower, double upper,
                   double velocity, double effort) {
        lower_limit_.resize(n);
        upper_limit_.resize(n);
        velocity_limit_.resize(n);
        effort_limit_.resize(n);
        for (unsigned int i = 0; i < n; ++i) {
            lower_limit_(i) = lower;
            upper_limit_(i) = upper;
            velocity_limit_(i) = velocity;
            effort_limit_(i) = effort;
        }
    }
};

rocos::JntArray makeJntArray(unsigned int n, double start = 1.0) {
    rocos::JntArray q(n);
    for (unsigned int i = 0; i < n; ++i) {
        q(i) = start + static_cast<double>(i);
    }
    return q;
}

rocos::JntArray makeConstJntArray(unsigned int n, double val = 0.0) {
    rocos::JntArray q(n);
    for (unsigned int i = 0; i < n; ++i) {
        q(i) = val;
    }
    return q;
}

}  // namespace


using rocos::Result;
namespace {
struct Fixture {
    std::filesystem::path directory;
    std::filesystem::path config;
    std::filesystem::path urdf;
    FakeHardware hw;
    FakeModel model;
    Fixture() {
        char pattern[]="/tmp/rocos-impedance-XXXXXX";
        auto* temp=mkdtemp(pattern);
        REQUIRE(temp!=nullptr);
        directory=temp;
        auto base=std::filesystem::path(__FILE__).parent_path()/"data/dynamics_id";
        urdf=base/"robot.urdf";
        config=directory/"controller.yaml";
        auto yaml=YAML::LoadFile((base/"controller.yaml").string());
        for (const auto key: {"urdf","hardware","rigid_model","friction"})
            yaml[key]=(base/yaml[key].as<std::string>()).string();
        yaml["gravity_preload_error_limit"]=YAML::Load("[0.5,0.5]");
        yaml["friction_velocity_deadband"]=YAML::Load("{enabled: true, joints: {joint_1: {zero_below: 0.005, full_above: 0.015}, joint_2: {zero_below: 0.008, full_above: 0.020}}}");
        write(yaml);
        model.SetLimits(2,-2,2,3,50);
        hw.fake_position_=makeConstJntArray(2,.1);
        hw.fake_velocity_=makeConstJntArray(2,0);
        hw.hold_target_=hw.fake_position_;
        rocos::IdentifiedJointImpedanceController reference(config.string());
        hw.holding_torque_.data=reference.gravityTorque(hw.fake_position_.data);
    }
    ~Fixture() { std::filesystem::remove_all(directory); }
    void write(const YAML::Node& node) { std::ofstream(config)<<node; }
    void bind(rocos::JointImpedanceController& ctrl) {
        REQUIRE(ctrl.SetHardware(&hw)==Result::NoError);
        REQUIRE(ctrl.SetModel(&model)==Result::NoError);
    }
};
}

TEST_CASE_FIXTURE(Fixture,"Reject missing or mismatched identification without hardware writes") {
    SUBCASE("No config") {
        rocos::JointImpedanceController ctrl;
        REQUIRE(ctrl.SetHardware(&hw)==Result::NoError);
        CHECK(ctrl.SetModel(&model)==Result::ResourceUnavailable);
        CHECK(ctrl.SetReady()==Result::ResourceUnavailable);
    }
    SUBCASE("Missing model file") {
        auto yaml=YAML::LoadFile(config.string());
        SUBCASE("Rigid") { yaml["rigid_model"]=(directory/"missing.json").string(); }
        SUBCASE("Friction") { yaml["friction"]=(directory/"missing.json").string(); }
        write(yaml);
        rocos::JointImpedanceController ctrl(config.string(),urdf.string());
        REQUIRE(ctrl.SetHardware(&hw)==Result::NoError);
        CHECK(ctrl.SetModel(&model)!=Result::NoError);
    }
    SUBCASE("Friction hash missing / temperature unsupported") {
        auto yaml=YAML::LoadFile(config.string());
        auto friction=YAML::LoadFile(yaml["friction"].as<std::string>());
        SUBCASE("Missing hash") { friction.remove("urdf_hash"); }
        SUBCASE("Temperature requires sensor") {
            friction["joint_parameters"]["joint_1"]["viscous_temperature_slope"]=.01;
        }
        auto path=directory/"friction.json";
        std::ofstream(path)<<friction;
        yaml["friction"]=path.string(); write(yaml);
        rocos::JointImpedanceController ctrl(config.string(),urdf.string());
        REQUIRE(ctrl.SetHardware(&hw)==Result::NoError);
        CHECK(ctrl.SetModel(&model)!=Result::NoError);
    }
    SUBCASE("Wrong URDF") {
        rocos::JointImpedanceController ctrl(config.string(),config.string());
        REQUIRE(ctrl.SetHardware(&hw)==Result::NoError);
        CHECK(ctrl.SetModel(&model)!=Result::NoError);
    }
    SUBCASE("Wrong live binding") {
        hw.wrong_binding_=true;
        rocos::JointImpedanceController ctrl(config.string(),urdf.string());
        REQUIRE(ctrl.SetHardware(&hw)==Result::NoError);
        CHECK(ctrl.SetModel(&model)!=Result::NoError);
    }
    SUBCASE("Live torque rate lower than configured") {
        hw.torque_rate=50;
        rocos::JointImpedanceController ctrl(config.string(),urdf.string());
        REQUIRE(ctrl.SetHardware(&hw)==Result::NoError);
        CHECK(ctrl.SetModel(&model)!=Result::NoError);
    }
    SUBCASE("Missing preload comparison limit") {
        auto yaml=YAML::LoadFile(config.string());
        yaml.remove("gravity_preload_error_limit"); write(yaml);
        rocos::JointImpedanceController ctrl(config.string(),urdf.string());
        REQUIRE(ctrl.SetHardware(&hw)==Result::NoError);
        CHECK(ctrl.SetModel(&model)!=Result::NoError);
    }
    CHECK(hw.events.empty());
    CHECK_FALSE(hw.stopped_);
}

TEST_CASE_FIXTURE(Fixture,"CSP preflight rejects unsafe handoffs before torque or mode write") {
    rocos::JointImpedanceController ctrl(config.string(),urdf.string());
    bind(ctrl);
    SUBCASE("Holding torque disagrees with gravity") { hw.holding_torque_(1)+=0.6; }
    SUBCASE("Not stationary") { hw.fake_velocity_(0)=0.03; }
    SUBCASE("Following error") { hw.hold_target_(0)+=.1; }
    SUBCASE("Actual mode not CSP") { hw.actual_mode_=10; }
    SUBCASE("Disabled") { hw.enabled_=false; }
    SUBCASE("Missing feedback mapping") { hw.missing_feedback_=true; }
    SUBCASE("Nonfinite torque feedback") { hw.holding_torque_(1)=std::numeric_limits<double>::quiet_NaN(); }
    CHECK(ctrl.SetReady()!=Result::NoError);
    CHECK(hw.events.empty());
    CHECK_FALSE(hw.stopped_);
}

TEST_CASE_FIXTURE(Fixture,"Preload pure model gravity before mode request and require actual CST feedback") {
    rocos::JointImpedanceController ctrl(config.string(),urdf.string());
    bind(ctrl);
    const auto initial=hw.fake_position_;
    auto expected=hw.holding_torque_;
    hw.holding_torque_(0)+=.1; // Must not substitute measured torque.
    SUBCASE("Successful handoff") {
        REQUIRE(ctrl.SetReady()==Result::NoError);
        REQUIRE(hw.events.size()==2);
        CHECK(hw.events[0]=="torque");
        CHECK(hw.events[1]=="mode");
        CHECK(hw.wait_for_signal_count_>=6);
        CHECK(hw.last_set_mode_==10);
        CHECK(hw.last_set_torque_.data.isApprox(expected.data,1e-12));
        CHECK(ctrl.GetInitialPosition().data.isApprox(initial.data));
        CHECK(ctrl.GetStiffness()(0)==20);
        CHECK(ctrl.GetDamping()(0)==4);
        // A scheduler cycle sharing the final handoff timestamp is ignored once.
        CHECK(ctrl.UpdateCmd(initial)==Result::NoError);
        CHECK(hw.events.size()==2);
        hw.WaitForSignal();
        CHECK(ctrl.UpdateCmd(initial)==Result::NoError);
        CHECK(hw.events.size()==3);
        CHECK(hw.last_set_torque_.data.isApprox(expected.data,1e-12));
    }
    SUBCASE("Feedback never confirms torque following") {
        hw.mode_confirmed_=false;
        CHECK(ctrl.SetReady()!=Result::NoError);
        CHECK(hw.stopped_);
    }
    SUBCASE("Enable lost at switch") {
        hw.lose_enable_on_switch_=true;
        CHECK(ctrl.SetReady()==Result::NotEnabled);
        CHECK(hw.stopped_);
    }
}

TEST_CASE_FIXTURE(Fixture,"Runtime impedance uses real state and configured rate limit") {
    rocos::JointImpedanceController ctrl(config.string(),urdf.string());
    bind(ctrl);
    REQUIRE(ctrl.SetReady()==Result::NoError);
    const auto before=hw.last_set_torque_;
    auto target=hw.fake_position_;
    target(0)+=.01;
    hw.WaitForSignal();
    REQUIRE(ctrl.UpdateCmd(target)==Result::NoError);
    CHECK(hw.last_set_torque_(0)-before(0)==doctest::Approx(.1));
    CHECK(ctrl.SetStiffness(makeConstJntArray(2,10))==Result::NoError);
    CHECK(ctrl.SetDamping(makeConstJntArray(2,2))==Result::NoError);
    CHECK(ctrl.SetStiffness(makeConstJntArray(1,2))!=Result::NoError);
    CHECK(ctrl.SetFrictionScale(1.1)!=Result::NoError);
    CHECK(ctrl.SetFrictionScale(0)==Result::NoError);
    CHECK(ctrl.SetFrictionDeadband(makeConstJntArray(2,.01),makeConstJntArray(2,.02))==Result::NoError);
    CHECK(ctrl.SetFrictionDeadband(makeConstJntArray(2,.02),makeConstJntArray(2,.01))!=Result::NoError);
    CHECK(ctrl.SetFrictionDeadbandEnabled(false)==Result::NoError);
    CHECK(ctrl.SetGravityPreloadErrorLimit(makeConstJntArray(2,1))!=Result::NoError);
    CHECK(ctrl.LoadIdentifiedModel(config.string())!=Result::NoError);
}

TEST_CASE_FIXTURE(Fixture,"CST safety violations stop without publishing another torque") {
    rocos::JointImpedanceController ctrl(config.string(),urdf.string());
    bind(ctrl);
    REQUIRE(ctrl.SetReady()==Result::NoError);
    auto target=hw.fake_position_;
    hw.WaitForSignal();
    REQUIRE(ctrl.UpdateCmd(target)==Result::NoError);
    const auto count=hw.events.size();
    hw.WaitForSignal();
    SUBCASE("Speed limit") { hw.fake_velocity_(0)=-.401; }
    SUBCASE("Position limit") { hw.fake_position_(0)=3; }
    SUBCASE("Target limit") { target(0)=3; }
    SUBCASE("Nonfinite target") { target(0)=std::numeric_limits<double>::quiet_NaN(); }
    SUBCASE("Torque magnitude") { REQUIRE(ctrl.SetStiffness(makeConstJntArray(2,1000))==Result::NoError); target(0)+=.1; }
    SUBCASE("Actual torque limit") { hw.holding_torque_(0)=51; }
    SUBCASE("Mode feedback lost") { hw.actual_mode_=8; }
    SUBCASE("Torque following lost") { hw.mode_confirmed_=false; }
    SUBCASE("Lost enable") { hw.enabled_=false; }
    SUBCASE("Feedback unavailable") { hw.missing_feedback_=true; }
    SUBCASE("Cycle gap") { hw.timestamp_+=21000; }
    SUBCASE("Repeated frame") { hw.timestamp_-=1000; }
    SUBCASE("Cycle period changed") { hw.dt_us_=2000; }
    CHECK(ctrl.UpdateCmd(target)!=Result::NoError);
    CHECK(hw.stopped_);
    CHECK(hw.events.size()==count);
    CHECK(ctrl.UpdateCmd(target)!=Result::NoError);
}

TEST_CASE_FIXTURE(Fixture,"Friction deadband affects only friction, not damping or rigid model") {
    rocos::IdentifiedJointImpedanceController ref(config.string());
    const auto q=hw.fake_position_.data;
    Eigen::VectorXd dq(2); dq<<.004,-.007;
    Eigen::VectorXd tau=ref.computeTorque(q,dq,q);
    CHECK(ref.frictionTorque().isZero(1e-12));
    ref.setFrictionDeadbandEnabled(false);
    Eigen::VectorXd unfiltered=ref.computeTorque(q,dq,q);
    CHECK((unfiltered-tau).isApprox(ref.frictionTorque(),1e-12));
    CHECK_FALSE(ref.frictionTorque().isZero(1e-12));
    dq<<.01,-.014; // Midpoints: weights exactly 0.5.
    ref.computeTorque(q,dq,q);
    Eigen::VectorXd full=ref.frictionTorque();
    ref.setFrictionDeadbandEnabled(true);
    ref.computeTorque(q,dq,q);
    CHECK(ref.frictionTorque().isApprox(full*.5,1e-12));
    dq<<.02,-.03;
    ref.computeTorque(q,dq,q); full=ref.frictionTorque();
    ref.setFrictionDeadbandEnabled(false); ref.computeTorque(q,dq,q);
    CHECK(ref.frictionTorque().isApprox(full,1e-12));
}

TEST_CASE_FIXTURE(Fixture,"Existing GenerateCmd reference and IK contract remains intact") {
    rocos::JointImpedanceController ctrl(config.string(),urdf.string());
    bind(ctrl);
    rocos::JntArray target;
    CHECK(ctrl.GenerateCmd(rocos::Reference{hw.fake_position_},target)==Result::NoError);
    CHECK(target.data.isApprox(hw.fake_position_.data));
    CHECK(ctrl.GenerateCmd(rocos::Reference{rocos::Frame{}},target)==Result::NoError);
    model.ik_should_fail_=true;
    CHECK(ctrl.GenerateCmd(rocos::Reference{rocos::Frame{}},target)==Result::IkCalcFail);
    CHECK(hw.events.empty());
}

TEST_CASE_FIXTURE(Fixture,"Damping ratio is calculated from positive definite inertia and retains coefficient floor") {
    auto yaml=YAML::LoadFile(config.string());
    yaml["kp"]=YAML::Load("[20,20]");
    yaml["kd"]=YAML::Load("[0,0]");
    yaml["damping_ratio"]=YAML::Load("[1.2,1.2]");
    write(yaml);
    rocos::IdentifiedJointImpedanceController modelRef(config.string());
    auto q=hw.fake_position_.data;
    const Eigen::VectorXd computed=modelRef.effectiveDamping(q);
    const Eigen::VectorXd inertia=modelRef.dampingInertiaDiagonal();
    REQUIRE(inertia.size()==2);
    CHECK((inertia.array()>0).all());
    CHECK(computed.isApprox((2.4*(20*inertia.array()).sqrt()).matrix(),1e-12));
    Eigen::VectorXd zero=Eigen::VectorXd::Zero(2);
    CHECK_THROWS(modelRef.setDampingRatio(Eigen::VectorXd::Constant(2,2.1)));
    modelRef.setGains(zero,Eigen::VectorXd::Constant(2,3));
    CHECK(modelRef.effectiveDamping(q).isApprox(Eigen::VectorXd::Constant(2,3)));
    rocos::JointImpedanceController ctrl(config.string(),urdf.string());
    bind(ctrl);
    REQUIRE(ctrl.SetReady()==Result::NoError);
    CHECK(ctrl.GetStiffness()(0)==20);
    CHECK(ctrl.GetDampingRatio()(0)==doctest::Approx(1.2));
    CHECK(ctrl.GetDamping().data.isApprox(computed));
    CHECK(ctrl.SetDampingRatio(makeConstJntArray(2,1.4))==Result::NoError);
    hw.WaitForSignal();
    REQUIRE(ctrl.UpdateCmd(hw.fake_position_)==Result::NoError);
    CHECK(ctrl.GetDamping().data.isApprox(computed*(1.4/1.2)));
}

TEST_CASE_FIXTURE(Fixture,"Indefinite identification is never silently patched into damping inertia") {
    auto yaml=YAML::LoadFile(config.string());
    auto rigid=YAML::LoadFile(yaml["rigid_model"].as<std::string>());
    for (size_t i=0;i<rigid["rigid_parameters"].size();++i)
        rigid["rigid_parameters"][i]=-rigid["rigid_parameters"][i].as<double>();
    const auto path=directory/"negative-rigid.json";
    std::ofstream(path)<<rigid;
    yaml["rigid_model"]=path.string();
    yaml["damping_ratio"]=YAML::Load("[1.2,1.2]");
    write(yaml);
    SUBCASE("Strict default reference rejects non-positive mass matrix") {
        rocos::IdentifiedJointImpedanceController ref(config.string());
        CHECK_THROWS(ref.effectiveDamping(hw.fake_position_.data));
        rocos::JointImpedanceController ctrl(config.string(),urdf.string());
        bind(ctrl);
        CHECK(ctrl.SetReady()!=Result::NoError);
        CHECK(hw.events.empty());
    }
    SUBCASE("Explicit URDF inertia is only a damping reference") {
        yaml["damping_inertia_source"]="urdf_reference"; write(yaml);
        rocos::IdentifiedJointImpedanceController ref(config.string());
        CHECK((ref.effectiveDamping(hw.fake_position_.data).array()>0).all());
        CHECK(ref.gravityTorque(hw.fake_position_.data).isApprox(-hw.holding_torque_.data));
    }
}

TEST_CASE_FIXTURE(Fixture,"ForceLimit records exact joint, phase and model components after safety stop") {
    rocos::JointImpedanceController ctrl(config.string(),urdf.string());
    bind(ctrl);
    REQUIRE(ctrl.SetReady()==Result::NoError);
    auto q=hw.fake_position_;
    hw.WaitForSignal();
    REQUIRE(ctrl.UpdateCmd(q)==Result::NoError);
    auto cursor=rocos::LogManager::instance().query("",100)["next_id"].get<std::string>();
    const auto count=hw.events.size();
    std::string phase;
    SUBCASE("Raw command") {
        REQUIRE(ctrl.SetStiffness(makeConstJntArray(2,1000))==Result::NoError);
        q(1)+=.1;
        phase="requested_before_rate";
    }
    SUBCASE("Measured torque") {
        hw.holding_torque_(1)=31;
        phase="actual_feedback";
    }
    hw.WaitForSignal();
    auto& logs=rocos::LogManager::instance();
    auto* producer=logs.createRtProducer();
    REQUIRE(producer!=nullptr);
    rocos::bindRtLogProducer(producer);
    rocos::setRtLogEpoch(static_cast<uint64_t>(rocos::logNowMicros()));
    rocos::setRtLogCycle(59013,0);
    const auto fault=ctrl.UpdateCmd(q);
    rocos::bindRtLogProducer(nullptr);
    CHECK(fault==Result::ForceLimit);
    CHECK(hw.stopped_);
    CHECK(hw.events.size()==count);
    std::string log;
    for (int attempt=0;attempt<200;++attempt) {
        log.clear();
        const auto record=logs.query(cursor,100);
        for (const auto& e:record["events"]) {
            const auto message=e["message"].get<std::string>();
            if (e["code"]==static_cast<int>(Result::ForceLimit) && message.find("cycle=59013 ")!=std::string::npos)
                log+=message+"\n";
        }
        if (log.find("previous_sent=")!=std::string::npos && log.find("damping=")!=std::string::npos) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    logs.releaseRtProducer(producer);
    CHECK(log.find("phase="+phase)!=std::string::npos);
    CHECK(log.find("joint=2")!=std::string::npos);
    CHECK(log.find("joint=1")==std::string::npos);
    CHECK(log.find("limit=30.000000")!=std::string::npos);
    CHECK(log.find("actual_torque=")!=std::string::npos);
    CHECK(log.find("requested_torque=")!=std::string::npos);
    CHECK(log.find("rigid=")!=std::string::npos);
    CHECK(log.find("friction=")!=std::string::npos);
    CHECK(log.find("spring=")!=std::string::npos);
    CHECK(log.find("damping=")!=std::string::npos);
    CHECK(log.find("q_des=")!=std::string::npos);
}
