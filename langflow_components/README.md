# ROCOS Robot Control — Langflow 自定义 Tool 组件

Langflow 自定义组件集，导出列表见 [rocos/__init__.py](rocos/__init__.py)。下文描述客户端代码，当前协议按 [Apifox 核对规则](../AGENTS.md#rocos-api-source-of-truth) 确认。

## 架构

```
用户输入 "往右一点点"
  → RocosSemanticCache.query()       ← 语义缓存查询 (~0.5s)
  → 命中? → RocosSafeExecutor        ← 安全执行 + 自动记录
  → 未命中? → Agent LLM推理 → ...   ← ~8s
  → RocosSafeExecutor.execute()
    → 读状态 → 安全检查 → 执行 → WaitMove → 自动记录 → 缓存学习
```

## 组件列表

| 类别 | 组件 | 说明 |
|------|------|------|
| **配置** | `RocosConfig` | API 基础 URL 配置 |
| **状态查询** | `GetRobotState`, `GetRobotInfo`, `GetRobotEnabled`, `GetRobotURDF`, `GetMotionStatus`, `GetScriptStatus` | 机器人状态信息 |
| **基础控制** | `EnableRobot`, `DisableRobot`, `SetWorkMode` | 使能/禁用/工作模式 |
| **运动控制** | `MoveJ`, `MoveL`, `MotionStop`, `MotionPause`, `MotionResume`, `WaitMove` | 核心运动指令 |
| **点动** | `JogStart`, `JogStop` | 关节/笛卡尔/零空间点动 |
| **坐标系** | `GetToolFrames`, `GetToolFrame`, `SetToolFrame`, `ActivateToolFrame`, `RemoveToolFrame` | 工具坐标系 CRUD |
| **坐标系** | `GetObjectFrames`, `GetObjectFrame`, `SetObjectFrame`, `ActivateObjectFrame`, `RemoveObjectFrame` | 工件坐标系 CRUD |
| **坐标系** | `LoadFrames`, `SaveFrames` | YAML 批量导入/导出 |
| **Lua 脚本** | `UploadScript`, `RunScript`, `PauseScript`, `ResumeScript`, `StopScript` | 脚本管理 |
| **语义层** | `RocosAgentPrompt`, `RocosSafeMoveL`, `RocosSafeExecutor`, `RocosSmartExecutor` | 提示词、执行检查和缓存路由 |
| **容错** | `RocosErrorRecovery`, `ResetRobotFault` | 错误恢复 + 复位 |
| **自进化** | `RocosSemanticCache`, `RocosMemory`, `RocosReflect`, `RocosKnowledge` | 缓存/记忆/自省/知识 |

## 加载组件

从仓库根目录执行。下面只启动已安装的 Langflow，模型密钥通过本地环境提供。不要在仓库内保存密钥。

```bash
export LANGFLOW_COMPONENTS_PATH="$PWD/langflow_components"
langflow run
```

仓库提供 [New Flow.json](../langflow_workflows/New%20Flow.json) 作为工作流样例。导入前检查节点、模型设置和目标地址。也可查看 [工作流生成器](gen_flow.py) 及其输出说明。

[start.sh](start.sh) 的 `--rocos` 分支仍向控制器传递旧的 `--sim=true`，当前 [App 入口](../src/rocosAppMain.cpp) 不支持该参数。不能依靠此选项隔离实机。需要联调时须先核对授权、后端与配置，见 [仿真环境说明](../docs/architecture/rocos_controller_architecture.md#simulation)。

## 源码入口

- [组件目录](rocos/) 每个启用的组件单独存放。`_internal/*.disabled` 保留历史实现，当前导入清单见上方链接。
- [配置](rocos/rocos_config.py) · [执行检查](rocos/rocos_safe_executor.py) · [缓存路由与执行](rocos/rocos_smart_executor.py) · [试验脚本](experiment.py)

## 安全模型

以下概括 `RocosSafeExecutor` 的客户端检查。具体条件取决于动作类型，不能用作实机安全保证。

```text
读状态 → 检查 STOPPED+enabled
       → 检查笛卡尔单步 ≤5cm
       → 检查关节单步 ≤0.3rad
       → 检查速度 ≤0.5
       → 执行 MoveL/MoveJ/Nullspace
       → WaitMove
       → 自动记录 Memory
       → 自动学习 SemanticCache
```

失败分层：
- 规划失败（IK、限位等）时，先核对实际状态、目标和参数，避免自动重试。
- 执行故障时核查错误和实际设备状态。复位、重新使能和重发运动指令均须满足项目的操作边界。
