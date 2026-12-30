<!--
 Copyright (c) 2021 'Yang Luo, luoyang@sia.cn'

 This software is released under the MIT License.
 https://opensource.org/licenses/MIT
-->

<div align="center">
  <img src="./rocos-app.png" alt="" height="150">
  <h1>ROCOS-Application</h1>
  <blockquote>The Application of Robotics for ROCOS </blockquote>
</div>
:warning: Rocos-App is under development, not finished~ :thinking:

应用版本由 [CMakeLists.txt](CMakeLists.txt) 的 `project` 和 `ROCOS_APP_VERSION_PRERELEASE` 组合生成。共享内存 ABI 2 与 v1 不兼容，主站和 App 必须同步重编译、停机升级。版本号不代表已完成实机验收；维护规则见 [版本维护 skill](.agents/skills/rocos-version-maintenance/SKILL.md)。

## Introduction

ROCOS-App 是 Linux 上的 C++17 机器人控制器，提供运动规划、硬件适配、HTTP 服务和 Lua 脚本执行。

[文档导航](docs/README.md) · [开发协作规则](AGENTS.md) · [配置说明](config/README.md) · [文档检查](docs/README.md#maintenance)

首次接入或跨仓库排障，请从 [ROCOS 控制器软件架构与使用指南](docs/architecture/rocos_controller_architecture.md) 开始。文档包含六个核心仓库的调用关系、配置与资源复用、Talon 无头仿真示例及实机检查顺序。

## 工具管理与六点法标定

已接入 Viz 的真实工具管理、六点采集与标定计算。工具保存到所选设备配置同目录的 `frames.yaml`，支持重命名、激活与重启恢复；标定计算后需明确保存并单独激活。操作顺序、坐标约定和接口衔接见 [六点法标定与工具管理](docs/guides/tool_calibration.md)。

## 控制器信息基线

查看 [信息序列化实现](src/robot_info_json.hpp) 和 [预期行为测试](test/http_control_rights_test.cc)，驱动单位迁移见 [配置说明](config/README.md#驱动器单位变换)。[早期信息模型说明](https://github.com/rocos-sia/rocos-app/blob/3c850caa06f81084ef965968bf88837610fb1f9b/README.md#L27-L31) 只供追溯。接口契约、应用和信息模型各有独立的版本号。

现场判断还需核对实际设备与总线状态。配置中的从站条目不能证明设备在线。查询现行协议时按 [接口核对规则](AGENTS.md#rocos-api-source-of-truth) 刷新 [Apifox ROCOS API](https://app.apifox.com/project/8387612)。

## Dependencies

- Linux x86_64、C++17。系统依赖包括 Boost、Eigen3、yaml-cpp、LibArchive、OpenSSL、urdfdom、TinyXML 和 TinyXML2。Ubuntu 22.04 的安装命令见 [DEB 构建](docs/development/releases.md#本地构建)。
- 初始化仓库固定的 `rocos-shm`、Pinocchio 3.9.0 和 `pin_ik` 子模块。Ruckig、NLopt、Boost.SML、Lua、sol2 等随源码提供。以 [构建清单](CMakeLists.txt) 启用的目标为准。

Pinocchio 安装、自有类型边界及分阶段测试结果见 [后端迁移实现与验证](docs/design/pinocchio_backend_migration.md)。完整命令见下方构建示例。

## Usage

### CMake Presets

使用预设需要 **CMake 3.21+** 和 **Ninja**，以及项目原有的编译依赖。根目录的 `CMakePresets.json` 提供以下配置：

| 预设 | 构建类型 | 用途 |
| --- | --- | --- |
| `debug` | Debug | 日常开发、断点调试 |
| `release` | Release | 优化构建、性能测试 |
| `relwithdebinfo` | RelWithDebInfo | 优化构建并保留调试符号 |
| `minsizerel` | MinSizeRel | 优先减小产物体积 |

在仓库根目录执行，以下以 `debug` 为例，替换预设名即可切换：

```bash
git submodule update --init 3rdparty/rocos-shm 3rdparty/pinocchio 3rdparty/pin_ik
bash cmake/build_pinocchio.sh build
cmake --list-presets
cmake --preset debug -DCMAKE_PREFIX_PATH="$PWD/build/deps/prefix"
cmake --build --preset debug --parallel 2
ctest --preset debug

# 只构建控制器和指定测试，执行对应测试
cmake --build --preset debug --target rocosAppMain move_joint_test --parallel 2
ctest --preset debug -R '^move_joint_test$'
```

测试前先构建相应测试目标。仅构建 `rocosAppMain` 不会生成测试程序。`--parallel` 可按机器资源调整，测试预设默认输出失败详情。硬件使能和机器人运动集成程序仍需在明确准备好的硬件/模拟器环境中手动运行。

各配置独立使用 `build/<预设名>/`，可执行文件、动态库、编译数据库分别位于其下的 `bin/`、`lib/`、`compile_commands.json`。CMake 不再将 YAML、URDF 或脚本复制到 `bin/`。

支持 CMake Presets 的 IDE 可直接选择上述配置。个人编译器路径或额外缓存变量可放入根目录 `CMakeUserPresets.json`，继承仓库预设；该文件已加入 Git 忽略规则。

未使用预设时，原有 CMake 3.15+ 的手动方式仍可使用：`cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug -DCMAKE_PREFIX_PATH="$PWD/build/deps/prefix"`，随后执行 `cmake --build build --parallel 2`。

共享内存使用 [rocos-shm](https://github.com/rocos-sia/rocos-shm) 子模块，实际固定提交用 `git ls-tree HEAD 3rdparty/rocos-shm` 核对（包 2.0.0，ABI 2，Linux x86_64）。
`src/shared_memory_config.hpp` 仅保留兼容 include；不要在 App 内复制协议实现或跟随 main 构建。
更新依赖时需同步编译主站、App 与监控工具，并运行
`ctest --preset release -R '^(rocos_shm_v2|shared_memory_config_test|app_config_test|hardware_test)$'`。
前两个测试使用隔离的测试总线，覆盖 ABI 拒绝、跨进程邮箱握手和 Hardware 的 v2 PDO 读写，不连接真实设备。

### 启动配置

`rocosAppMain` 的部署默认入口为 `/opt/rocos/config/app.yaml`。源码运行显式选择仓库中的 [config/app.yaml](config/app.yaml)，示例为 Talon 七轴机械臂、ECM 主站、无安装工具。

```bash
# 离线检查：解析配置、URDF 和关节绑定，不连接硬件
./build/release/bin/rocosAppMain --config=config/app.yaml --check_config
# 导出有效快照以及供独立主站使用的配置，然后退出
./build/release/bin/rocosAppMain --config=config/app.yaml --export_config=/tmp/talon-config
# 准备好对应主站或仿真环境、快照目录权限后启动
./build/release/bin/rocosAppMain --config=config/app.yaml
```

全部发行配置与模型资源位于 `config/`：`robots/talon/` 保存型号、硬件、ECM、URDF、mesh 和 ENI；`devices/talon_001/` 保存设备安装与辨识引用；`tools/` 保存工具包。硬件的 `joint_name` 直接绑定关节，不再使用独立 `joint_binding.yaml`。

每个路径相对**声明它的 YAML 文件**，用户覆盖中的路径相对 `user.yaml`。优先级为内置默认值 → 基础文件 → 单份 `user.yaml` → 显式 HTTP 命令行参数。详细字段、部署权限、覆盖示例和独立主站的兼容边界见 [配置说明](config/README.md)。


## 整机动力学辨识与阻抗验证

通过独立程序直接使用 Hardware 执行激励轨迹、采集实测力矩并验证辨识模型。
构建命令、模型导出脚本和配置方法见 [Dynamics ID README](examples/dynamics_id/README.md)。


## Contributor

:bust_in_silhouette: **Yang Luo (luoyang@sia.cn)**

:framed_picture: Icon Designed by :**Yuhan Ying (1027649507@qq.com)**

## DEB 发布

见 [DEB 打包与内测发布](docs/development/releases.md)。
