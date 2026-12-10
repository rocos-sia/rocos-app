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

#include <cstdint>
#include <chrono>
#include <optional>
#include <vector>

#include "drive_interface.hpp"
#include "ft_sensor_interface.hpp"
#include "io_inteface.hpp"
#include "result.hpp"
#include "servo_settings.hpp"

namespace rocos {

struct FeedbackSnapshot {
  JntArray position, velocity, torque, load;
  uint64_t sample_time_ns{0}, source_time_us{0};
};
struct TorqueControlFeedback {
  FeedbackSnapshot sample;
  std::vector<int8_t> modes;
  std::vector<uint16_t> status;
};
struct TorqueControlLimits {
  double lower, upper, velocity, effort, torque_rate;
};
struct OutputSnapshot {
  JntArray position, torque;
  int8_t mode{0};
};
class HardwareInterface : public DriveInterface,
                          public FTSensorInterface,
                          public IOInteface {
 public:
  virtual ~HardwareInterface() = default;

  virtual bool Reset() = 0;

  // 清零 CSP 速度前馈并重置指令微分基准；无映射的硬件可忽略。
  virtual void ClearVelocityOffset() {}

  /// @brief 清除硬件/驱动报警。实现层应清除 Fault/Alarm，但不直接进入运动使能态。
  // 在已下使能状态预置当前实际位置并清除运动输出；绝不发送上使能控制字。
  virtual Result PrepareCspHold(JntArray&, bool /*simulation*/) { return Result::ResourceUnavailable; }
  // 已使能 CST→CSP：先预置实际位置，再确认 CSP，最后清零旧力矩。
  virtual Result PrepareEnabledCspHold(JntArray&) { return Result::ResourceUnavailable; }
  virtual Result VerifyCspState(bool /*enabled*/, bool /*simulation*/) const { return Result::ResourceUnavailable; }
  virtual Result ClearFault() {
    return Result::FunctionNotSupported;
  }

  virtual void WaitForSignal() = 0;
  virtual Result ReadFeedbackSnapshot(FeedbackSnapshot& s) {
    s.position=GetPosition(); s.velocity=GetVelocity(); s.torque=GetTorque(); s.load=GetLoadTorque();
    s.sample_time_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    return Result::NoError;
  }
  virtual Result CheckFeedbackFreshness(uint64_t) const { return Result::NoError; }
  virtual OutputSnapshot GetOutputSnapshot() const { return {}; }
  // 必须是真实的 6061/6041/6077 反馈；不支持的硬件拒绝力矩控制。
  virtual Result ReadTorqueControlFeedback(TorqueControlFeedback&) { return Result::ResourceUnavailable; }
  virtual std::vector<TorqueControlLimits> GetTorqueControlLimits() const { return {}; }
  /// @brief 已下发的关节位置目标，按 model index 排列；真实硬件从输出 PDO 读回。
  virtual JntArray GetCmdPosition() const { return GetOutputSnapshot().position; }
  virtual void RequestSafetyStop() noexcept { try { SetDisabled(); } catch (...) {} }
  virtual bool SafetyStopRequested() const { return false; }


  /// @brief Control cycle period from shared memory, unit: microseconds.
  ///        1 kHz -> 1000. Master (mujoco/ecm) writes EcatBus::dt; app reads it.
  virtual uint32_t GetDt() const {
    return 1000;
  };

  // 位置控制器在限位/速度检查前应用硬件联动约束。
  virtual Result ApplyPositionCoupling(JntArray& /*q*/) const {
    return Result::NoError;
  }

  // 按 model index 返回配置；空值表示该硬件未提供伺服导数限制。
  virtual std::vector<JointDerivativeLimits> GetJointDerivativeLimits() const {
    return {};
  }

  /// @brief 设置 model index → drive id 映射表（建模层到硬件层的轴绑定）
  virtual Result SetJointBinding(const std::vector<int32_t>& /*model_index_to_drive_id*/) {
    return Result::FunctionNotSupported;
  }

  /// @brief 清除当前的轴绑定映射表
  virtual void ClearJointBinding() {}

  /// @brief 获取当前的 model index → drive id 映射表
  virtual std::vector<int32_t> GetJointBinding() const {
    return {};
  }

  /// @brief 获取真实的硬件伺服驱动器数量（不含绑定映射）
  virtual int GetDriveNum() const {
    return 0;
  }

  /// @brief 获取所有硬件伺服驱动器的 id 列表
  virtual std::vector<int32_t> GetDriveIds() const {
    return {};
  }

  /// @brief 按模型关节索引读取传感器力矩 [N·m]，缺 PDO 映射或标定时返回空值。
  virtual std::optional<double> GetJointSensorTorque(int32_t /*model_index*/) const {
    return std::nullopt;
  }
};
}  // namespace rocos
