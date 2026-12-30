# ROCOS-App 文档导航

先确定要做的事。查当前行为时对照代码、配置和实际验证结果。查设计取舍或复现实验时，先确认材料对应的提交、设备、后端及工况。

| 任务 | 从这里开始 |
| --- | --- |
| 第一次接手项目 | [跨仓库架构与启动链](architecture/rocos_controller_architecture.md#topology) → [构建预设](../README.md#cmake-presets) → [配置和覆盖](../config/README.md) |
| 调查运动与伺服 | [控制链](architecture/rocos_controller_architecture.md#app) · [运动执行器](architecture/motion_fsm_executor_design.md) · [librocos 客户端](../librocos/README.md) |
| 准备模型与仿真 | [Talon 型号](../config/robots/talon/README.md) · [MuJoCo 模板](../config/robots/talon/mjcf/README.md) · [仿真示例](architecture/rocos_controller_architecture.md#simulation) |
| 核实 HTTP 契约 | [Apifox ROCOS API](https://app.apifox.com/project/8387612) · [核对步骤](../.agents/skills/rocos-api-maintenance/SKILL.md) · [服务实现](../src/robot_http_server.cpp) |
| 开发与交付 | [共用规则](../AGENTS.md) · [版本维护](../.agents/skills/rocos-version-maintenance/SKILL.md) · [文档检查](#maintenance) |
| 使用示例和夹具 | [辨识示例](../examples/dynamics_id/README.md) · [Langflow](../langflow_components/README.md) · [KDL 回归基线](../test/data/README.md) · [辨识夹具](../test/data/dynamics_id/README.md) |

**接口与试验边界**　仅 Apifox 在线 OpenAPI 定义当前契约。下面的实现说明、返回码和快照只提供背景。未刷新在线协议时，说明当前契约未核实。运行前确认设备、环境和授权；历史测试通过不代表当前版本已通过实机验收。

## 架构与控制链

- [控制器架构与使用指南](architecture/rocos_controller_architecture.md) · 六个仓库、启动链、仿真与排障，保留原始核对基线
- [运动状态机与执行器](architecture/motion_fsm_executor_design.md) · FSM、Executor 和 Command 的职责及失败路径
- [伺服通信如何跟随 App 周期](architecture/servo_cycle_driven_communication.md) · 控制周期与 UDP 节拍的关系

## 操作指南

- [工具管理与六点法标定](guides/tool_calibration.md) · 工具坐标、保存与激活
- [工具包与安装覆盖](guides/tool_packages.md) · 工具资源、安装变换与 TCP
- [动力学辨识与阻抗验证入口](guides/dynamics-id-hardware.md) · 转到示例项目，区分离线检查与实机执行
- [伺服时序诊断](guides/servo_timing_diagnostics.md) · 按需采集、读懂逐周期记录
- [日志与诊断](guides/logging_system.md) · 运行配置、记录路径及当时的验证范围

## 专项设计与实现

查 Lua 时，从 [脚本引擎](../src/lua_script_engine.cpp) 和 [脚本测试](../test/lua_script_engine_test.cc) 入手。历史示例注释中的本地 OpenAPI 文件已停用，接口定义以在线核对结果为准。

- [运动预览](design/motion-preview.md) · 规划副本和预览限制
- [UDP 伺服](design/move_servo_design.md) · 会话、节拍与执行设计
- [Mimic 关节](design/mimic_joint_behavior_and_kinematics.md) · 绑定、约束推导及当时尚未解决的问题
- [Pinocchio 迁移实现](design/pinocchio_backend_migration.md) · 自有类型边界与后端验证
- [RCI 状态机与 Viz](design/rci_state_machine_and_viz_design.md) · 待命、交接的设计目标，实施情况见验证记录
- [TOOL 点动参考点](design/tool_jog_tcp.md) · TCP 与法兰参考点的实现差异

## 构建与发布

- [DEB 打包与发布](development/releases.md) · 本地构建、离线验证、标签触发条件

## 验证与排障

原报告的相对 `build/` 路径指向实验机器上的产物，仓库不分发这些日志、截图和测量数据。阅读时区分实验结论、后续修复与当前状态。

### 逆运动学

- [闭合轨迹对比](verification/ik/ik_closed_path_comparison_report.md) · pin_ik 与 TRAC-IK 实验
- [固定构型验证方案](verification/ik/ik_fixed_configuration_plan.md) · 对照条件和判断方法
- [固定构型验证结果](verification/ik/ik_fixed_configuration_test_report.md) · AJM 对照试验
- [逆解与工作空间](verification/ik/ik_solver_selection_and_workspace_report.md) · 求解器选择、漂移和采样
- [常驻线程验证](verification/ik/pin_ik_persistent_servo_test_report.md) · 长测前置条件

### 伺服

- [稳定性与安全性初测](verification/servo/servo_stability_safety_test_report.md) · 原报告判为不通过，须连同复测记录阅读
- [UDP 四项修复复测](verification/servo/servo_udp_fix_validation.md) · 仅覆盖定向修复
- [IK 候选与限速器](verification/servo/servo_ik_candidate_analysis.md) · 逐周期诊断
- [单次 IK 复测](verification/servo/servo_single_ik_retest.md) · 修改范围与复测结果
- [连续性保护](verification/servo/servo_continuity_guard_report.md) · 参考偏离与反馈保护
- [固定 jerk 试验](verification/servo/servo_j10000_nonsingular_test_report.md) · 非奇异姿态下的特定工况
- [librocos 关节位置伺服](verification/servo/librocos_joint_servo_online_test_report.md) · 在线测试条件与结果
- [Franka 方案对照](verification/servo/librocos_franka_joint_servo_comparison_report.md) · 与关节伺服基线比较
- [J6/J7 正弦示例复核](verification/servo/librocos_joint_6_7_sine_safety_review.md) · 保留保护条件变更记录

### 节拍排障

- [UDP 节拍问题与排查](servo_timing_root_cause_and_diagnosis.md) · 保留源码注释引用的路径，包含周期统计和历史对照

### 模式与控制权交接

- [阻抗模式交接内测](verification/identified_impedance_mode_handoff_internal_test.md) · CSP/CST 切换
- [RCI 与 Viz 联调](verification/rci_state_machine_and_viz_implementation_report.md) · 实施范围和验证环境

## 历史档案

以下资料保留原结论与当时的局限。旧配置、旧命令和接口表不用于当前部署。固定提交链接用于回看历史版本，离线查阅可用 `git show 提交号:文件路径`。

### 早期方案

- [运动执行器早期设计](archive/design/motion_fsm_executor_design_old.md) · 与后续设计保留差异
- [日志系统修改计划](archive/design/logging_system_modification_plan.md) · 实施前方案
- [Pinocchio 迁移评估](archive/design/pinocchio_backend_migration_assessment.md) · 迁移前的替代方案和取舍
- [关节绑定方案比较](archive/design/joint_binding_design_comparison.md) · 旧 JointBinding 方案
- [关节映射计划](archive/design/joint_binding_hardware_mapping_plan.md) · 独立映射表的历史设计
- [Lua 实施计划](archive/design/lua.md) · 早期脚本引擎设计
- [libfranka 通信资料](archive/design/libfranka_udp.md) · 外部实现参考

### 问题分析与评审

- [旧配置目录清理](archive/reviews/config_yaml_usage_analysis.md) · 旧 YAML 文件与读取关系
- [运动对象生命周期](archive/reviews/motion_check.md) · 当时的所有权与销毁路径
- [执行器实现审查](archive/reviews/motion_executor_code_review.md) · 对照 FSM 设计的历史偏差
- [Talon 扭矩通道](archive/reviews/talon_joint_torque_channels_analysis.md) · 保留旧问题与后续换算更新

### 接口历史与快照

- [HTTP 开发日志](archive/api/dev_log.md) · 接口相关的历史变动
- [控制权设计](archive/api/http_api_control_rights.md) · 历史设计
- [HTTP 需求文档](archive/api/http_api_design.md) · 早期接口迁移计划
- [返回码汇总](archive/api/http_api_return_codes.md) · 当时的定义与差异
- [返回码变更表](archive/api/robot_http_server_changed_codes_table.md) · 旧值与计划值
- [HTTP 测试记录](archive/api/http_api_test_record.md) · 旧命令行与试验条件
- [HTTP 测试与评估](archive/api/test_evaluation.md) · 历史测试方案
- [控制器信息快照](archive/api/robot-info-v2.openapi.json) · 保留原 JSON，仅用于追溯

## 参考附件

- [状态机示意图](assets/fsm.png) · 历史图示，状态以源码和测试为准
- [思灵工业版 API 手册（PDF）](assets/%E6%80%9D%E7%81%B5%E6%9C%BA%E5%99%A8%E4%BA%BA%E5%B7%A5%E4%B8%9A%E7%89%88API%E6%89%8B%E5%86%8C%28C%26C%2B%2B%E7%89%88%29%20V2.16.0.pdf) · 外部参考资料，不定义 ROCOS 接口

<a id="maintenance"></a>

## 如何维护文档

- 操作步骤放 `guides/`，当前架构放 `architecture/`，专项方案放 `design/`，构建和发布放 `development/`。每份资料在此页提供入口，任务说明尽量链接原文，不重复维护版本号。
- 验证记录放 `verification/`，写清提交、工况、判据、证据位置和未测项。早期或已被替代的设计放 `archive/`，标明关联的新资料。保留从源码直接引用的节拍排障路径。
- 移动文件时按 [文档维护步骤](../.agents/skills/rocos-doc-maintenance/SKILL.md) 核对链接。仓库根目录执行下列离线检查，检查器只读文件，不启动服务或控制器。

```bash
python3 scripts/check_docs.py
python3 -m unittest discover -s test -p 'test_check_docs.py'
git diff --check
```

检查范围为 Git 跟踪和未忽略的新 Markdown 文件（排除第三方与构建资源）、相对链接、常用标题及显式锚点、代码行号范围、Claude 与 Copilot 对公共规则的引用、项目技能目录和名称、文档索引及 README 的版本声明。不会打开外部网址或验证报告中的性能、实时性及硬件结论。代码块、普通路径文本和跨仓库引用仍需人工核对。
