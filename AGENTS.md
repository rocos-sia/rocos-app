# ROCOS-App 协作规则

Linux C++17 机器人控制器。先看任务涉及的源码与测试，再按需查 [文档导航](docs/README.md)。本文件维护各 AI 工具共用的项目规则。

## 工作边界

- 先看 `git status --short` 和相关差异，保留用户改动。修改源文件，勿改 `build/`、打包副本或生成的 `ver.h`。避免无关格式化和第三方改动。
- 默认离线验证。启动控制器、连接设备、使能、发运动指令或运行相关集成程序前，需明确操作授权并核实已准备的硬件或仿真环境、配置、主站、总线 ID 和周期。测试名称、仿真模板或通过编译均不能证明现场安全。
- 源码入口与状态见 [主程序](src/rocosAppMain.cpp)、[Robot](src/robot.cpp)、[执行器](src/executor.cpp) 和 [硬件层](src/hardware.cpp)。修改状态转换时区分请求受理、执行完成、停止和下使能。实时路径沿用[有界事件通道](docs/guides/logging_system.md#实时入口与隔离)，避免阻塞 I/O 和普通日志锁。

## 按任务取证

| 任务 | 先看什么 | 如何核对 |
| --- | --- | --- |
| 构建与测试 | [CMake 目标](CMakeLists.txt)、[预设](CMakePresets.json)、[构建步骤](README.md#cmake-presets) | 先初始化固定子模块和 Pinocchio 3.9.0，配置时传入安装前缀。预设需 CMake 3.21+ 和 Ninja |
| 配置与模型 | [配置说明](config/README.md)、[解析实现](src/app_config.cpp)、[源码入口](config/app.yaml) | 路径相对声明它的 YAML。默认值 → 基础配置 → 单份 `user.yaml` → 显式 HTTP 参数。硬件 `joint_name` 绑定关节 |
| 设计与历史 | [系统架构](docs/architecture/rocos_controller_architecture.md)、相关实现及测试 | 设计说明目标，实际行为查源码和运行证据。试验结论只适用于记录的基线。整理文档按 [文档维护技能](.agents/skills/rocos-doc-maintenance/SKILL.md) 执行 |

部署默认读取 `/opt/rocos/config/app.yaml`。源码运行显式选 `--config=config/app.yaml`。当前入口无 `--sim`，由配置选择后端。离线检查用 `--check_config`；`--export_config=<目录>` 会写出快照，使用独立目录。

## ROCOS API Source of Truth

接口实现、联调、测试、文档和解释均先按 [rocos-api-maintenance](.agents/skills/rocos-api-maintenance/SKILL.md) 通过 MCP 刷新并读取 Apifox「ROCOS API」在线 OpenAPI 及所需引用。它是唯一接口契约。无法访问时明确标注“当前契约未核实”，不以本地快照、返回码表或代码代替。对照 [服务实现](src/robot_http_server.cpp) 报告差异，勿擅改契约。路由或错误码变化须核对相关文档，线上写入需相应授权和回读。

## 修改与验证

- 延续周边缩进，不引入 Tab。新文件按 [.clang-format](.clang-format) 的 Google 基线，已有四空格区块保持原样。文件名用 `snake_case`，类和对外函数用 `PascalCase`，内部函数用 `lowerCamelCase`，成员用 `lower_case_`，常量和宏用 `UPPER_SNAKE_CASE`。
- 使用 RAII，禁止裸 `new/delete`，优先 `std::unique_ptr`，仅共享所有权时用 `std::shared_ptr`。重写标注 `override`，按语义使用 `const`、`noexcept` 和常量引用。解引用前检查外部指针，处理返回值和 I/O 错误。解释与关键注释用中文，保留英文术语。
- 运动、控制器或 API 行为改变时补回归。沿用 [doctest](test/doctest.h)，测试放 `test/<feature>_test.cc`，新目标通过 `add_test` 注册。独立程序未必在 CTest 中。示例（已配置 debug 预设）：

```bash
cmake --build --preset debug --target move_joint_test --parallel 2
ctest --preset debug -R '^move_joint_test$'
```

交付时说明实际命令、结果、未测项及硬件或仿真假设。文档改动运行 `python3 scripts/check_docs.py`。PR 说明行为变化和关联问题，UI 变化附截图。

## 提交与版本

每次提交前（含纯文档）及处理版本、内测或发布时，先读 [rocos-version-maintenance](.agents/skills/rocos-version-maintenance/SKILL.md)。以根 `CMakeLists.txt` 为唯一版本源。用户未明确内测、patch 或目标版本时，先询问再定版，不能按分支或提交类型猜测。每个提交只更新一次，重试复用已核实的本次更新，版本与改动同一提交。仅编辑不递增。

只暂存本次范围，核查 `git diff --cached` 与 `git diff --cached --check`。提交说明优先用 `feat:`、`fix:`、`docs:`、`chore:` 或 `example:`。版本维护不自动授权提交、打标签、推送或发布。
