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

#include "types.hpp"

#include "hardware_interface.hpp"
#include "model_interface.hpp"

namespace rocos {

class ControllerInterface {
 public:
  virtual ~ControllerInterface() = default;
  virtual bool Reset() = 0;

  /// @brief 控制器就绪：同步硬件并设置安全的初始指令
  ///  - 位置类控制器：SetPosition(curr) + CSP
  ///  - 力矩类控制器：SetTorque(重力补偿) + CST
  virtual Result SetReady() = 0;

  virtual Result SetHardware(HardwareInterface* hardware) = 0;
  virtual Result SetModel(ModelInterface* model) = 0;
  virtual Result GenerateCmd(const Reference& ref_in, JntArray& q_cmd) = 0; //TODO: 更新Cmd但是不发送
  virtual Result UpdateCmd(const JntArray& q_cmd) = 0; //TODO: 发送Cmd

  // 位置控制器可消费规划速度，其他控制器保留原来的指令接口。
  virtual Result UpdateCmd(const JntArray& q_cmd, const JntArray& /*velocity_ref*/) {
    return UpdateCmd(q_cmd);
  }
};

}  // namespace rocos