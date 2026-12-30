# GitHub Copilot · ROCOS-App

仓库共用规则见 [AGENTS.md](../AGENTS.md)。开始任务先读该文件，按 [文档导航](../docs/README.md) 查找关联资料。若上下文只包含本文件，先补读任务对应的规则和技能。

- 补全代码时遵循周边 C++17 风格和缩进。显式使用 `override`，按语义使用 `const`、`noexcept` 和常量引用。沿用现有错误处理与日志入口，实时路径避免阻塞。
- 生成核心逻辑时一并提供 [doctest](../test/doctest.h) 回归用例，按 [CMake 清单](../CMakeLists.txt) 注册。回答简明，用中文解释原因，给可应用的差异或完整逻辑块。
- 默认离线，不自行启动控制器、使能或发运动指令。接口任务先按 [API 技能](../.agents/skills/rocos-api-maintenance/SKILL.md) 刷新 Apifox，无法访问时标明契约未核实。
- 每次准备提交（含文档）先按 [版本技能](../.agents/skills/rocos-version-maintenance/SKILL.md) 处理。未指定更新类型时先询问，版本与本次改动一起提交。
