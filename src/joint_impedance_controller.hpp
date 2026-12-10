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
#pragma once

#include "controller_interface.hpp"
#include <memory>
#include <mutex>
#include <string>

namespace rocos {

class IdentifiedJointImpedanceController;

/// @brief 使用通过验证的动力学及摩擦辨识模型；不得回退到名义模型。
class JointImpedanceController : public ControllerInterface {
public:
    explicit JointImpedanceController(std::string configPath = {}, std::string activeUrdf = {});
    ~JointImpedanceController() override;

    bool Reset() override;
    Result SetReady() override;
    Result SetHardware(HardwareInterface* hardware) override;
    Result SetModel(ModelInterface* model) override;
    Result GenerateCmd(const Reference& ref_in, JntArray& q_cmd) override;
    Result UpdateCmd(const JntArray& q_cmd) override;

    /// @brief 设置关节刚度系数 K_p [Nm/rad]
    Result SetStiffness(const JntArray& K);
    /// @brief 设置关节阻尼系数 K_d [Nm·s/rad]
    Result SetDamping(const JntArray& D);
    Result SetDampingRatio(const JntArray& ratio);
    JntArray GetDampingRatio() const;

    // 两份模型作为一个事务加载；禁止运行中替换模型。
    Result LoadIdentifiedModel(const std::string& configPath);
    Result SetFrictionScale(double scale);
    Result SetFrictionDeadband(const JntArray& zeroBelow, const JntArray& fullAbove);
    Result SetFrictionDeadbandEnabled(bool enabled);
    Result SetGravityPreloadErrorLimit(const JntArray& limit);
    JntArray GetInitialPosition() const;

    /// @brief 获取关节刚度系数 K_p [Nm/rad]
    [[nodiscard]] JntArray GetStiffness() const;
    /// @brief 获取关节阻尼系数 K_d [Nm·s/rad]
    [[nodiscard]] JntArray GetDamping() const;

    /// @brief 设置导纳虚拟惯量 M [kg·m²]（导纳模式参数）
    Result SetInertia(const JntArray& M);
    /// @brief 设置关节力矩零飘 τ_offset [Nm]（导纳模式参数）
    Result SetTorqueOffset(const JntArray& tau_offset);
    /// @brief 设置控制周期 dt [s]（导纳模式参数）
    Result SetDt(double dt);

private:
    Result ValidateState(const TorqueControlFeedback& fb, const JntArray& target) const;
    Result ValidateTorqueCommand(const JntArray& tau_cmd) const;
    Result ReadFreshFeedback(TorqueControlFeedback& fb, bool wait);
    Result CheckMode(const TorqueControlFeedback& fb, int8_t mode) const;
    Result CheckPreload(const TorqueControlFeedback& fb, const JntArray& gravity) const;
    Result CheckLoaded() const;
    Result StopOnFailure(Result rc);
    Result LoadModelLocked(const std::string& path);
    mutable std::mutex mutex_;
    std::string config_path_, active_urdf_;
    std::unique_ptr<IdentifiedJointImpedanceController> identified_;
    std::vector<TorqueControlLimits> live_limits_;
    JntArray preload_error_limit_, initial_position_;
    uint64_t last_sample_us_{0};
    uint32_t cycle_us_{0};
    bool active_{false};
    bool first_update_{false};

    HardwareInterface* hardware_{nullptr};
    ModelInterface* model_{nullptr};
    JntArray last_torque_;

    JntArray K_p_;           // 刚度系数 [Nm/rad]
    JntArray K_d_;           // 阻尼系数 [Nm·s/rad]

    // 导纳模式参数
    JntArray M_;             // 虚拟惯量 [kg·m²]
    JntArray tau_offset_;    // 关节力矩零飘 [Nm]
    double dt_{0.001};       // 控制周期 [s]

    static constexpr int8_t CST_MODE = 10;               // Cyclic Synchronous Torque
};

} // namespace rocos
