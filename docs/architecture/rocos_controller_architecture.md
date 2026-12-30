# ROCOS 控制器软件架构与使用指南

> 代码基线为 2026-12-21 的本地检出，具体提交见[核对记录](#evidence)。本文面向开发者、集成人员和代码 agent。首次接触项目时，先确认运行的是哪份 `app.yaml`、哪个后端和哪个总线 ID，再决定从哪一层排查。

**最小运行组合是一个 App 加一个后端。** 实机选择 ECM 或 IgH，仿真选择 MuJoCo。它们在同一台 Linux 主机上通过 SHM v2 交换过程数据。Viz 和外部程序经 App 操作机器人。`rocos-resources` 提供可复用文件，部署时选用，不参加周期控制。

### GitHub 仓库与当前版本分支

当前开发使用的版本分支与 GitHub 默认分支一致，核对日期为 2026-12-21。需要复现本文的验证时，请使用[核对记录](#evidence)中的固定提交。

| 仓库 | GitHub 地址 | 当前版本分支 |
|---|---|---|
| `rocos-app` | [rocos-sia/rocos-app](https://github.com/rocos-sia/rocos-app) | [v3](https://github.com/rocos-sia/rocos-app/tree/v3) |
| `rocos-ecm` | [thinkexist1989/rocos-ecm](https://github.com/thinkexist1989/rocos-ecm) | [v3](https://github.com/thinkexist1989/rocos-ecm/tree/v3) |
| `rocos-igh` | [rocos-sia/rocos-igh](https://github.com/rocos-sia/rocos-igh) | [v3](https://github.com/rocos-sia/rocos-igh/tree/v3) |
| `rocos-shm` | [rocos-sia/rocos-shm](https://github.com/rocos-sia/rocos-shm) | [main](https://github.com/rocos-sia/rocos-shm/tree/main) |
| `rocos-mujoco` | [rocos-sia/rocos-mujoco](https://github.com/rocos-sia/rocos-mujoco) | [v3](https://github.com/rocos-sia/rocos-mujoco/tree/v3) |
| `rocos-viz` | [rocos-sia/rocos-viz](https://github.com/rocos-sia/rocos-viz) | [v3](https://github.com/rocos-sia/rocos-viz/tree/v3) |
| `rocos-resources`（独立资源库） | [rocos-sia/rocos-resources](https://github.com/rocos-sia/rocos-resources) | [main](https://github.com/rocos-sia/rocos-resources/tree/main) |

| 我现在要做什么 | 从哪里开始 | 成功判据 |
|---|---|---|
| 了解六个核心仓库及依赖方向 | [1. 部署与仓库](#topology) | 能指出谁创建共享内存、谁写目标、谁负责时钟 |
| 查一条运动从请求到驱动的路径 | [2. App 控制链](#app) · [3. 控制入口](#clients) | 能区分受理、执行、完成、停止和下使能 |
| 定位掉周期、PDO 不匹配或主站没就绪 | [4. SHM](#shm) · [5. 三种后端](#backends) | 核对实例、周期、方向、位宽、状态和反馈新鲜度 |
| 换机器人、移植标定或装工具 | [6. 配置](#configuration) · [7. 资源复用](#resources) | 有效配置中的型号、设备、轴序、单位及工具上下文一致 |
| 构建并做无硬件验证 | [8. 构建与检查](#build) · [9. Talon 无头仿真](#simulation) | 离线检查通过，仿真时七轴绑定完成并进入未使能 `IDLE` |
| 接入实机或配置前端 | [10. 实机顺序](#hardware) · [11. Viz](#viz) | 主站与 App 分别确认就绪，知道谁持有控制权 |
| 修复问题、扩展功能或复核结论 | [12. 排障](#diagnostics) · [13. 修改入口](#maintenance) · [14. 核对记录](#evidence) | 有可复现的配置、源码入口、测试结果与验证范围 |

**读取约定**　文中 `App` 指 `rocos-app`，`ECM`、`IgH`、`SHM`、`MuJoCo`、`Viz` 分别指对应的 `rocos-*` 仓库。单仓内的路径相对该仓库根目录，跨仓示例假设各仓库互为同级目录。命令使用 Bash。涉及实际启动的代码块与离线校验分开列出。

**依据**　参考飞书[《ROCOS 控制器软件架构设计说明》](https://rocos-sia.feishu.cn/wiki/R4Hkw0KmUi6XemkEDkecYgdmnQf)正文标注的 2026-10-28 基线，以当前构建目标、入口、解析器和运行调用链描述实际行为。ROCOS HTTP 接口定义的唯一依据是在线 [Apifox「ROCOS API」](https://app.apifox.com/project/8387612)。本次已核对控制权、状态、复位、伺服、RCI 和诊断相关定义，见[接口核对与差异](#api-check)。后续涉及请求、响应、鉴权或错误码时，先刷新在线 OpenAPI 并读取引用资源，再对照服务端和客户端。不要用旧规范或本地快照代替在线契约。

### 从旧规范迁移时先看这张表

| 旧规范定位 | 当前代码与使用决策 | 核对入口 |
|---|---|---|
| §1、§4 把 CFG 列入七个模块 | 本文聚焦六个核心仓库。原文中的 CFG 是离线工程编辑与导出工具，`.rcproj` 不直接交给控制进程。独立资源库与 CFG 职责不同，前者保存可复用资源。本文未评估 CFG 当前导出器。 | App `src/rocosAppMain.cpp`、`src/app_config.cpp`，资源库 `manifest.json` |
| §2 模型使用 KDL、TRAC-IK | 当前 `robot` 目标依赖 Pinocchio 3.9.0 和 `pin_ik`。普通 IK 与 mimic 耦合求解分支不同。 | App `CMakeLists.txt`、`cmake/pin_ik.cmake`、`src/model.cpp` |
| §3.1 把 UDP 伺服限定为 localhost | `MoveServo` 绑定 IPv4 `INADDR_ANY`，会话和发送端另做校验。RCI 与普通伺服共用执行路径。HTTP 监听地址不限制 UDP 绑定。 | App `src/move_servo.cpp`、`src/robot_http_server.cpp` |
| §3.3 四个消费者锁定同一个 SHM 提交 | 当前 Git 固定提交分为三种，ABI 仍为 2。对照头文件和实际构建版本，见[版本表](#evidence)。 | 各仓库 Git 子模块和 SHM `include/rocos_shm/` |
| §4.2 建议 ECM 使用 `ecm-legacy.yaml` | 当前 ECM 仅接受根级 `master` 映射，使用导出的 **`ecm.yaml`**。扁平旧格式会被拒绝。 | ECM `Main/Common/EcConfig.cpp` 中的 `LoadEcConfig` |
| §4.2 独立 IgH 仅列 v1 | 现有独立主站另支持 YAML 引用 ENI。App 导出 v2 与独立主站的格式差异仍存在。 | IgH `src/pdo_config.cpp` 中的 `loadPdoConfig` |
| §5.2 仿真入口指向 `config/config.yaml` | MuJoCo 当前默认读取 `config/talon/mjcf/mujoco.yaml`。App 的仿真连接配置另写，见[双进程示例](#simulation)。 | MuJoCo `src/main.cpp`，App `masterConfig` |
| §6 Lua 编辑与列表接入情况 | 当前 Viz 编程页已接入脚本列表、下载、上传、运行及调试操作。执行页仍有预览内容。 | Viz `Programming.tsx`、`Execution.tsx` |

<a id="topology"></a>
## 1. 部署与仓库

```mermaid
flowchart TB
    V["rocos-viz · 浏览器"] -->|"HTTP / JSON"| H
    V -->|"日志查询 / SSE"| D
    X["外部客户端 · librocos 等"] -->|"HTTP"| H
    X <-->|"会话内 UDP"| S
    subgraph Host["Linux 控制主机 · 同一 IPC 命名空间"]
        subgraph App["rocosAppMain 或嵌入式 App 进程"]
            H["RobotHttpServer"] --> R["Robot / FSM"]
            H --> L["LuaScriptEngine"]
            L --> R
            R --> E["Executor · Motion / Controller"]
            S["MoveServo"] <--> E
            E <--> M["Model"]
            E <--> W["Hardware / JointBinding"]
            D["DiagnosticsHttpServer"] --- G["LogManager"]
        end
        W -->|"OUT · RxPDO"| P[("SHM v2 · 每个 ID 一组对象")]
        P -->|"IN · TxPDO 与周期通知"| W
        P <--> B{"每个 ID 选一个后端"}
        B --- A["rocos-ecm"]
        B --- I["rocos-igh"]
        B --- J["rocos-mujoco"]
    end
    A <--> F["EtherCAT 从站"]
    I <--> F
    J <--> U["MuJoCo 物理模型"]
    Z["rocos-resources · 独立资源仓库"] -.->|"选取并部署"| C["现场配置与模型副本"]
    C -.-> R
    C -.-> B
```

实线表示运行时关系，虚线表示交付文件。图中的 SHM 是各进程映射的内存，后端选择框表示部署选择。两者都无需启动额外的转发进程。Viz 可在远端浏览器运行，Lua 在 App 内运行。

| 仓库 | 主要产物与责任 | 从哪里读起 |
|---|---|---|
| `rocos-app` | C++17。`rocosAppMain` 装配进程，`librobot.so` 承载 Robot、算法、硬件适配和服务，`liblogger.so` 承载日志与诊断。另有外部客户端库。 | [入口](../../src/rocosAppMain.cpp) → [配置](../../src/app_config.cpp) → [Robot](../../src/robot.cpp) → [Executor](../../src/executor.cpp) → [Hardware](../../src/hardware.cpp) |
| `rocos-ecm` | C++11。`rocos_ecm` 使用 Acontis EC-Master、链路层和 ENI 配置真实 EtherCAT 总线，向 SHM 发布状态及过程映像。 | `Main/Common/Linux/EcDemoMain.cpp` → `Main/Common/EcConfig.cpp` → `Main/ECM/EcDemoApp.cpp`、`EcShmV2.cpp` |
| `rocos-igh` | C++17。`rocos_igh_master` 使用 IgH `ecrt` 接口，完成从站配置、PDO 验证、实时收发、诊断与 SHM 发布。 | `src/main.cpp` → `src/ethercat_master.cpp` → `src/cyclic_task.cpp` |
| `rocos-shm` | C++11 头文件库 `rocos::shm`。定义固定布局、读写边界、生命周期、同步、命令邮箱。可选独立 C++17 Web 监视工具。 | `include/rocos_shm/{abi,access,shared_memory_config}.hpp`、`tools/shm_web/` |
| `rocos-mujoco` | C++17、MuJoCo 3.4.0。`rocos_mujoco_sim` 在后端位置模拟驱动状态、动力学与反馈，支持无头和带窗口构建。 | `src/main.cpp` → `src/mujoco_simulator.cpp`、`include/rocos_mujoco/` |
| `rocos-viz` | React、TypeScript、Zustand、Three.js。操作、示教、状态显示、编程、预览、工具标定、诊断日志。生产产物 `dist/`。 | `src/components/teach/TeachShell.tsx` → `src/hooks/`、`src/stores/` → `src/core/`、`src/scene/` |
| `rocos-resources`（独立） | 型号、设备、工具、脚本与配置模板，供选取、校验和复用。用户所称 `rocos-resource` 在本工作区为复数目录名。 | `manifest.json` → `config/` → `scripts/generate_manifest.py` |

### 1.1 三种集成方式

- **运行完整控制器**　启动一个后端，等周期可用后启动 `rocosAppMain`，最后连接 Viz 或其他客户端。可以无界面运行。
- **把控制器嵌入自有进程**　在 App 构建树中链接 `rocos::robot` 或聚合接口目标 `rocos::rocos_app`。参照 `main` 负责配置、日志、`Robot` 生命周期和退出处置，按需创建 Lua 与服务。此进程占用该 ID 的可写客户端位置。
- **在控制器外编程**　App 仓库的 `librocos/` 构建 `librocos::librocos` 静态客户端，通过网络使用已经运行的 App。常规任务也可使用 HTTP 客户端或由 App 执行 Lua。不要让外部程序同时写同一份 PDO。

### 1.2 五个独立的运行条件

| 判断 | 去哪里确认 | 仍需另行确认 |
|---|---|---|
| 资源与参数可解析 | `--check_config`、`effective.yaml` | 物理拓扑、PDO 对应关系、驱动状态 |
| IPC 可连接 | `ready`、ABI、尺寸、实例与布局 | 后端是否持续交换过程数据 |
| 总线具备业务条件 | 后端启动报告、OP、心跳、在线数及有效诊断 | CiA 402 各轴是否已下使能或已按目标模式使能 |
| Robot 处于可接受任务的状态 | FSM、工作模式、当前任务、RCI/脚本状态 | 谁拥有写控制权、请求是否适用 |
| 请求完成 | 当前任务的完成、错误和实际反馈 | 机器人是否达到预期物理位置及现场作业要求 |

同一 ID 保持一个创建者和一个可写 App。IPC 写端、HTTP 租约、RCI 会话和驱动使能分别管理。控制权释放、界面断开、停止轨迹与驱动下使能是不同事件。

<a id="app"></a>
## 2. App 进程与周期控制链

### 2.1 进程启动和退出

按 [`rocosAppMain.cpp`](../../src/rocosAppMain.cpp)、[`Robot::Robot`](../../src/robot.cpp) 和 [`Hardware::Hardware`](../../src/hardware.cpp) 的执行顺序阅读。

1. gflags 解析 `--config`，省略时读取 `/opt/rocos/config/app.yaml`。当前入口没有 `--sim`、`--urdf`、`--base` 或 `--tip`，通过 YAML 选择后端和运动链。`AppConfig::load` 组合配置，显式 HTTP 参数再覆盖，用最终值验证。初始化日志并检查资源目录。组合配置还会创建模型并验证关节绑定。
2. 指定 `--check_config` 或 `--export_config` 时，完成检查和可选导出即退出。这条路径会配置日志，可能创建目录及日志文件，不连接后端。
3. 正常组合启动写入 `$HOME/.local/state/rocos/config_snapshots/<设备 id>/effective.yaml`。要求 `HOME` 为绝对路径。随后先启动诊断服务，方便定位机器人构造失败。看到快照或诊断端口不表示控制服务已经就绪。
4. `Robot` 创建运行模型，要求组合配置目标为 `op`。`Hardware` 用 `ecat_id` 连接 SHM，等待首个周期，缓存 PDO，清速度偏置并将可用的目标位置预置为反馈位置，创建 CiA 402 状态机工作线程。**普通启动就可能写 PDO**。只想查看总线时使用只读监视工具。
5. Robot 配置 mimic 和周期等待超时，比对实际 `GetDt()` 与 `master.cycle`，建立轴映射，装载工具与负载。秒制算法步长 `dt_ = GetDt() / 1e6`。启动复位经 `prepareDisabledCsp` 尝试进入下使能的 CSP 保持状态，成功进入 `IDLE`，失败可能留在 `ERROR_STATE`。
6. 主函数构造 `LuaScriptEngine`，将同一个 Robot 交给 `RobotHttpServer`，异步启动控制服务。还要核对 FSM 和实际反馈，端口可访问不代表机器人可使能。
7. 正常接收 SIGINT/SIGTERM 后，主循环请求下使能、停止诊断服务，依靠对象析构回收线程和服务，最后关闭日志。主站是独立进程，停机顺序见[第 10 节](#hardware)。

### 2.2 四层状态不要混用

- **总线 AL 状态**　INIT、PREOP、SAFEOP、OP 描述通信阶段。主站维护和运动控制的进入条件不同。
- **驱动 CiA 402 状态**　各轴通过 Statusword/Controlword 切换。`SwitchOnDisabled`、`OperationEnabled` 分别用于确认下使能和上使能。驱动模式 CSP = 8、CSV = 9、CST = 10，与状态字分开核对。
- **Robot FSM**　由 Boost.SML 转移表和 `on_fsm_*` 动作管理。`IDLE` 为未使能空闲，`STOPPED` 是已使能的保持状态，`RCI` 为等待外控的保持状态。`IsRunning()` 只判断 `RUNNING`。`IsMotionBusy()` 从 `IsControlActive()` 中排除 `STOPPED`、`RCI`，暂停仍属忙。
- **工作模式和上层会话**　`work_mode_` 决定控制器，Motion 决定参考来源。HTTP 持权、活动脚本和 RCI 另有互斥检查。一个客户端持权不能改变 FSM 的准入条件。

```mermaid
stateDiagram-v2
    [*] --> ERROR_STATE
    ERROR_STATE --> RESETTING : 构造或复位
    RESETTING --> IDLE : 下使能 CSP 确认
    RESETTING --> ERROR_STATE : 恢复失败
    IDLE --> ENABLING
    ENABLING --> STOPPED : CSP 使能确认
    STOPPED --> STARTING : 点动或轨迹
    STARTING --> RUNNING
    STARTING --> STOPPED : 已到达或启动失败
    RUNNING --> STOPPED : 完成
    RUNNING --> PAUSING
    PAUSING --> PAUSED
    PAUSED --> RESUMING
    RESUMING --> RUNNING
    RUNNING --> STOPPING
    PAUSED --> STOPPING
    STOPPED --> RCI : 开启外控
    RCI --> STOPPED : 关闭外控
    STOPPED --> SERVOING : 普通伺服
    RCI --> SERVOING : 外控会话
    SERVOING --> STOPPING : 请求停止
    SERVOING --> RCI : 外控正常结束且保留外控
    SERVOING --> STOPPED : 普通完成
    STOPPING --> RCI : 保留外控
    STOPPING --> STOPPED : 普通停止
    STOPPING --> DISABLING : 停后下使能
    RCI --> DISABLING
    STOPPED --> DISABLING
    DISABLING --> IDLE
```

图中省略各状态到 `ERROR_STATE` 的通用错误边、暂停失败等分支。初始 `ERROR_STATE` 首次进入时只做标记。真正故障时，`on_fsm_error` 结束外控、请求保护停机、停止当前运动或中止伺服。`Hardware::RequestSafetyStop` 锁存标志，向可用控制字写 Quick Stop 请求并清速度偏置，函数返回时没有等待驱动确认。复位会检查反馈、重新准备 CSP 和保持参考，**复位不会自动上使能**。

### 2.3 以位置模式 MoveJ 为例

```mermaid
sequenceDiagram
    participant C as 客户端或 Lua
    participant R as Robot / FSM
    participant E as 控制线程 / Executor
    participant H as Hardware
    participant B as 后端
    C->>R: MoveJ 目标及速度、加速度、jerk 限制
    R->>R: 检查互斥和状态，触发 EventStartReq
    R->>R: STARTING 回调读取起点并 Reset 规划器
    R->>E: 成功后切换 Motion
    R-->>C: 提交结果
    loop 控制活动期间
        E->>E: Motion.GenerateRef
        E->>E: Controller.GenerateCmd
        E->>H: Controller.UpdateCmd 写入目标
        H-->>B: OUT / RxPDO
        opt 本轮完成或失败
            E->>R: 立即发完成或错误事件
            R->>R: 正常完成切到 MoveHold，错误进入 ERROR_STATE
        end
        opt 仍处于控制活动状态
            E->>H: 等待下一次周期通知
            B-->>H: 更新 IN / TxPDO 并通知
            H-->>E: 唤醒
        end
    end
```

这是逻辑先后关系。后端独立推进，App 不向后端逐次发同步 RPC。Motion 或 Controller 可在计算中按需读取反馈和调用模型。`Robot::MoveJ` 的成功返回只说明 FSM 接受事件，启动回调还可能遇到已到位或规划失败。跟踪 `on_fsm_starting`、状态迁移、错误日志和实测位置，不能靠一次返回或一次“非忙”判断成功。

| 执行位置 | 行为和时间来源 | 排查入口 |
|---|---|---|
| 后端周期任务 | 真实收发或仿真步进，发布反馈和时间，通知客户端 | 各后端周期函数，见[第 5 节](#backends) |
| `Hardware::smWorkingThread` | 单独处理驱动状态切换，每轮结束后睡眠 10 ms | `engageStateMachine`、`setDriverStates` |
| `rocos_control` | 使能确认且建立保持参考后启动。每轮先 `RunCycle`，仍活动才 `waitControlCycle`，在 `STOPPED` 及 `RCI` 也运行 | `Robot::startControlThread`、`RunCycle`、`Executor::Update` |
| `rocos_watchdog` | 约 1 ms 巡查，伺服成功初始化后武装。检查控制线程存活及推进时间，阈值由实际周期和 `max_missing_cycles` 决定 | `Robot::StartServo`、`startControlThread` |
| `rocos_servo_udp` | 会话期间收发数据，保留首点和最新命令，等周期结果发布状态 | `MoveServo::udpReceiveLoop`、`CompleteCycle` |
| HTTP、Lua、日志、诊断 | 分别处理请求、脚本、聚合与持久化、查询与流式输出 | `robot_http_server.cpp`、`lua_script_engine.cpp`、`log_manager.cpp`、`diagnostics_http_server.cpp` |

`Executor` 借用由 Robot 持有的 Motion、Controller 和 Hardware。`RunCycle` 在互斥锁内调用 `Update`，其顺序为 `GenerateRef → GenerateCmd → UpdateCmd`。任一步返回负值提前失败，其余阶段完成后正值汇总为 `PlanFinished`，零表示继续。伺服还执行 `CompleteCycle`。控制线程和 UDP 线程请求 `SCHED_RR/20`，看门狗请求 `SCHED_RR/21`，已有更高实时优先级可保留。调度失败可能只告警，需核对日志中的实际策略、周期分布和丢帧，分线程本身不保证硬实时。

### 2.4 Motion、Controller 和 Model 的实际选择

| 任务 | Robot 当前选择 | 修改前先确认 |
|---|---|---|
| 保持、MoveJ、MoveJ_IK | 保持使用 `MoveHold`。`MoveJoint` 按最大关节位移归一化，`UnitVelocityProfile` 使用 Ruckig 单自由度规划。MoveJ_IK 先算 IK | 保持时已使能 CSP 取最后目标位置，其他情况取反馈。目标耦合、起点、各项约束与步长都影响结果 |
| MoveL、MoveL_FK、MoveC | `MoveLineOffline`、`MoveCircleOffline`。MoveL_FK 先算目标 FK。Reset 阶段沿路径采样并以前一解作为 IK 种子 | 同名在线类也编进库，检查 `Robot` 具体实例化点。区分启动规划耗时、正常回放和停止处理 |
| 点动 | `MoveJog`、`MoveNullJog`、`MoveSvdJog` | 检查对应 Feed、续发间隔、超时减速、坐标系和工具。不要仅凭文件名选用 `move_jog_k.cpp` |
| 外部逐周期参考 | `MoveServo` + `ServoSignalProcessor` | 关节或笛卡尔参考、会话、首点、滤波、速率与制动约束，见[第 3 节](#clients) |
| 运动预览 | `Robot::PreviewMotion` 使用独立模型，单任务互斥，支持 MoveJ、MoveJ_IK、MoveL、MoveL_FK | 不进入 FSM、Executor 或硬件控制，不验证碰撞、驱动响应或实际轨迹跟踪 |

| `Robot::SetWorkMode` 的选择值 | 实现和驱动模式 | 边界 |
|---|---|---|
| `position` | `PositionController`，CSP | 复位与使能准备的默认模式。参考耦合、反馈、位置和指令步进都要检查 |
| `jnt_admit_teach` | `JointAdmittanceController`，CSP | 核对所需反馈与位置输出约束 |
| `jnt_imp` | `JointImpedanceController`，CST | 从已使能 `STOPPED` 且 CSP 进入。需有效 `robot.impedance_config`，验证辨识模型、URDF、绑定、限制与预载。保持使能切回 CSP 有专门交接逻辑 |
| `cart_imp` | `CartesianImpedanceController`，CST | 核对真实力矩通道、模式反馈与动力学参数，不能沿用关节阻抗的交接假设 |
| `zero_force_drag` | `ZeroForceDragController`，CST | 使用已知负载可跳过辨识。缺负载且未配置辨识位形时会初始化失败，当前 Robot 未提供默认位形列表 |
| `ee_admit_teach` | 入口明确拒绝 | 不列为可用工作模式 |

[`Model`](../../src/model.cpp) 从 URDF 的 `base_link` 到 `tip_link` 构造运动链，处理固定、旋转、连续和移动关节，保留相关惯性与有驱动的 mimic 旁支。Pinocchio 提供 FK、雅可比、逆动力学 RNEA 和普通正动力学 ABA 等。普通 IK 调用 `PIN_IK::CartToJnt`，有 mimic 时走 `solveCoupled` 的独立坐标迭代。输入轴序、目标参考系、种子、关节限位和结果 FK 都值得核查。

**实现边界**　`VirtualWallGuard` 编入库，示例入口为 [`VirtualWallMain.cpp`](../../src/VirtualWallMain.cpp)。当前默认 Robot 没有把它接入所有运动，不能据此承诺虚拟墙、工具或全臂碰撞保护。反馈有效性检查也不能替代独立的现场保护。

<a id="clients"></a>
## 3. 控制入口、会话和通信

| 通道 | 默认入口 | 使用者与边界 |
|---|---|---|
| 控制和静态网站 | TCP 8080，HTTP/JSON 和文件 | `RobotHttpServer`，Viz、HTTP 客户端、`librocos`。控制请求进入 Robot |
| 诊断 | TCP 8082，HTTP、SSE、文件 | `DiagnosticsHttpServer`，独立监听。日志查询和告警订阅不占用控制服务的监听端口 |
| 伺服 | UDP 8081，可在启动会话时选择 | `MoveServo` 在会话内打开。二进制格式见 [`servo_type.hpp`](../../src/servo_type.hpp)，高频参考不走 Viz 状态轮询 |
| 同机过程数据 | POSIX SHM 与命名信号量 | Hardware 和后端，无 TCP 端口。只读工具可旁路观察 |
| 现场 EtherCAT | 专用网卡 | ECM 或 IgH 与从站交换 PDO，按配置和能力执行非周期操作 |

### 3.1 普通控制、脚本与外控的所有权

1. **普通控制**　[`RobotHttpServer`](../../src/robot_http_server.cpp) 管理单一持有者，按 token、客户端标识和单调时钟检查租约。当前源配置空闲 TTL 为 300 秒。持权校验及心跳可续期，不能用普通状态读取代替心跳。平时区分控制请求被拒、规划失败、执行中止和通信超时。
2. **租约失效**　服务端在请求路径检查及清理过期持有者。普通伺服会话另有有效期。释放、过期及接管的处理分支不同，不能依靠浏览器关闭来停止已受理的运动或脚本。调试分支与专用停止操作也存在不同的鉴权路径。部署时将控制、诊断和伺服限制在受控网络中。
3. **Lua**　[`LuaScriptEngine`](../../src/lua_script_engine.cpp) 使用 sol2 和受限的 Lua 环境。`LoadFile` 从配置的脚本根目录读取，`LoadSource` 重建环境并编译到内存，本身不把源文件写进脚本目录。`Run` 从 Loaded 启动工作线程，`Step` 可从 Loaded 或 Paused 单步，钩子支持暂停、停止和调试。脚本的 `robot` 绑定使用同一个 Robot，关节序号从 1 开始。运动封装通常在工作线程调用 `WaitMove`，其内部没有总超时时限。脚本可使能和运动，加载与运行分开操作。
4. **RCI**　`Robot::EnableRci` 要求已使能、`STOPPED`、没有活动脚本。开启后保持参考并屏蔽普通运动、脚本运行及模式切换。`StartRciControl` 一次只接受一个会话。正常结束可回 `RCI`，`DisableRci` 才关闭外控并回 `STOPPED`，有会话时先进入停止流程。停止会话、关闭 RCI 和下使能需分别确认。
5. **不同的持权层**　普通伺服启动依赖普通租约。当前实现中 RCI 开关使用控制权，开启后的专用会话启动、停止不再检查普通租约。接管分支会请求关闭 RCI，普通释放或过期不替代关闭 RCI。Viz 进入外控后会释放普通租约。不要仅凭没有普通持有者判断可以接管，先看 `GetRciStatus`、`IsMotionBusy` 和脚本状态。

### 3.2 UDP 伺服如何与控制周期对齐

- `Robot::StartServo` 冻结当前 TCP 偏置并创建 `MoveServo`。协议版本为 2，使用紧凑二进制结构和 16 字节会话 ID，`MAX_DOF=10` 是这套伺服报文的容量，不是 SHM 从站数。笛卡尔目标为行主序 4×4 TCP 变换，转换到法兰目标后求 IK。
- 接收线程校验长度、版本和会话。RCI 还约束启动请求来源 IPv4，首个有效正序号绑定发送端地址和端口。序号 0 用于查询，不算新指令。首点单独保存并校验起始状态，随后按周期取最新有效命令，重复和倒序包不作为新目标。
- `ServoSignalProcessor` 处理滤波、参考约束与制动。`Executor::Update` 结束时调用 `CompleteCycle` 发布周期结果。收到数据包、控制周期采用命令和驱动实际到达分别需要证据。`MoveServo` 不支持普通轨迹的暂停与恢复。
- [`ServoSettings`](../../src/servo_settings.hpp) 默认低通与速率限制开启、截止频率 100 Hz、首条命令等待 1000 ms、连续缺帧触发阈值 20 周期。通信质量按最近最多 100 次控制周期是否取得新命令计数。满窗低于 0.90 且持续达到 100 个低质量周期会触发守护。突发包不会抵扣后续缺帧。配置读取见 `servo_settings_yaml.hpp`。
- 区分串流质量、控制线程进度、后端周期等待和硬件反馈新鲜度。它们有不同的计时点和处理路径。通信异常能受控制动时进入 `beginStop/processStop`，非法首点或反馈错误可直接失败。关闭通信质量检查不会消除其他保护。

**外部 C++ 客户端**　[`librocos/src/robot.cpp`](../../librocos/src/robot.cpp) 中 `readOnce/read` 经 HTTP 读取状态，`read` 默认轮询间隔 20 ms。`control` 目前走位置模式的 `JointPositions`，调用方须事先完成使能和 RCI 准备。客户端先用查询帧取得保持参考，再由新的 UDP 状态驱动回调，首次周期参数为零，随后按采样时间差计算。`MotionFinished` 后等待命令采用确认，停止并检查会话退出。不要把库示例当作离线测试执行。

<a id="api-check"></a>
### 3.3 在线接口核对与已知差异

**客户端如何判断下一步**　以下路径相对对应服务的根地址。Apifox 访问令牌仅用于查阅项目，机器人控制凭据由运行中的 App 单独签发。

| 任务 | 调用和判断依据 |
|---|---|
| 观察运行状态 | 用 `GET /api/control/status` 看普通持有者，用 `GET /api/robot/state` 看机器人。RCI 待命时，`data.control_active` 为真，`data.motion_busy` 和 `data.rci.control_active` 均为假。两次查询都不续租 |
| 申请与维持普通控制权 | `POST /api/control/acquire` 成功后保存 `data.token` 和 `data.client_id`。持权请求分别带 `X-Rocos-Control-Token` 和 `X-Rocos-Client-Id`。按返回的 `heartbeat_interval_seconds` 调用 `POST /api/control/heartbeat`，用毕调用 `POST /api/control/release`。已有持有者时不要自动调用 `takeover` |
| 区分普通伺服与 RCI | `/api/robot/servo/` 下的 `mode`、`start`、`stop` 和 `/api/robot/rci/` 下的 `enable`、`disable` 均为持权 POST。RCI 的 `POST start`、`POST stop`、`GET status` 无需普通控制头。关闭后查询 `/api/robot/rci/status`，确认 `enabled` 和 `control_active` 均为假 |
| 读取日志 | 在诊断端口发 GET 请求。`/api/logs` 查询内存中的告警及以上级别记录，`/api/logs/stream` 以 SSE 推送，`/api/logs/file/latest` 成功时返回当前日志文件的文本快照。后两者不能按普通 JSON 成功响应解析 |

| 接口 | Apifox 在线定义 | 本次代码基线与处理建议 |
|---|---|---|
| `POST /api/robot/reset` | 故障复位后进入 `STOPPED` 或 `IDLE` 都算成功 | [`Robot::ResetFault`](../../src/robot.cpp) 仅在下使能、`position` 模式的 `IDLE` 返回成功。[`handleReset`](../../src/robot_http_server.cpp) 成功消息仍写着 `STOPPED`。检查 `data.robot_state`、`data.enabled` 并复查实际状态，不能按消息文本判断可运动 |
| `POST /api/robot/servo/start` | 普通伺服 UDP 绑定 `127.0.0.1` | [`MoveServo::Reset`](../../src/move_servo.cpp) 对普通伺服和 RCI 均绑定 `INADDR_ANY`。普通会话仍校验会话 ID，但没有预设 HTTP 来源 IP。部署时单独核对 UDP 可达范围，不能根据 HTTP 回环地址推断 UDP 仅限本机 |

<a id="shm"></a>
## 4. rocos-shm 的跨进程约定

### 4.1 布局、方向与所有权

`include/rocos_shm/abi.hpp` 定义布局，`access.hpp` 定义原子访问和边界检查，`shared_memory_config.hpp` 管理映射、通知与邮箱。App `src/shared_memory_config.hpp` 是转发头。修改公共定义时从 SHM 仓库开始。

| POSIX 名称 | 创建者与更新方向 | 内容 |
|---|---|---|
| `/ecm_v2_{id}` | 后端创建并发布，客户端读取和按协议提交命令 | `ShmHeader`、`EcatBus`、从站和 PDO 描述、状态统计、单命令邮箱 |
| `/pd_input_v2_{id}` | 从站 → 后端 → App | IN，TxPDO，位置、速度、状态和传感器反馈 |
| `/pd_output_v2_{id}` | App → 后端 → 从站 | OUT，RxPDO，控制字、模式、位置、速度、力矩等目标 |
| `/sync_v2_{id}_{slot}` | 后端通知，指定槽位的客户端等待 | 10 个命名信号量，槽位 0–9。App 固定用 8 |

`Tx/Rx` 以从站为参照，`IN/OUT` 以主站和 App 为参照。Linux 下在 `/dev/shm` 看到的信号量文件通常带 `sem.` 前缀。ABI v2 面向 Linux x86_64，固定容量为 **50 个从站、每从站每方向 25 个 PDO 条目、每条命令的数据区最多 64 字节**。整个 `AsyncCommandBox` 为 128 字节。PDO 位偏移和长度都必须整字节对齐，且不越过映射区域。不要用本地宏放大容量。

1. 后端 `createSharedMemory` 先取得 owner 文件锁，再调整对象大小并产生新 `instance_id`。`createPdDataMemoryProvider` 创建两块过程映像。填充身份、能力、布局并通过校验后才 `publishReady`。
2. 客户端 `connect` 校验 `ROCOSHM2`、ABI、头和总线尺寸、就绪标志、实例与 PDO 区大小和布局。只读观察用 `connect(true)`，不消费通知。创建者互斥由锁保护，**部署者还需保证同一 ID 只有一个写客户端**。
3. `notifyClients` 仅在槽内没有待取通知时补发，消费者落后会合并通知。它不缓存每帧，也不让多个读写字段自动构成一致快照。标量走 `atomicLoad/atomicStore`，PDO 按已校验的偏移、长度和类型复制。
4. `Hardware` 在构造时先等待首帧，默认此时没有超时。Robot 随后才按 `ceil(dt_us × max_missing_cycles / 1000)` 配置至少 1 ms 的等待超时。首帧一直等时优先查后端启动进度与槽位冲突。
5. `dt`、各周期统计和墙钟 `timestamp` 单位为 µs，`heartbeat_mono_ns` 是单调时钟 ns。`ReadFeedbackSnapshot` 要求所有模型轴都有位置、速度，前后时间戳变化则最多尝试 3 次，要求反馈年龄不大于 20 个周期。跨时钟相减会产生错误诊断。
6. 正常关闭时创建者只移除自己拥有的对象。异常退出后先停旧客户端和写端，确认旧映射不再被使用，再启动后端和 App。不要全局清理 `/dev/shm`，不要依赖旧连接自动切换到新实例。

### 4.2 非实时命令邮箱

`executeCommand` 同一时间处理一笔事务。客户端等待时长和请求截止时间分别计算，默认各 1000 ms。请求用 `instance_id`、`cmd_id`、单调时钟截止时间及 `supported_cmds` 约束。客户端将 `BOX_IDLE` 置为 `BOX_REQUESTED`，后端预检通过才进入 `BOX_PROCESSING`，校验失败可直接发布失败。终态为 `BOX_SUCCESS`、`BOX_FAILED` 或 `BOX_TIMEOUT_UNKNOWN`，只有消费与实例和命令 ID 匹配的终态后才回到空闲。

客户端本地等待超时且状态仍为请求中或处理中时，`OUTCOME_UNKNOWN` 表示原事务仍待决。用 `pollCommand` 续查，区分 `BUSY`、终态和 `STALE_INSTANCE`。若已收到 `BOX_TIMEOUT_UNKNOWN`，则本笔事务已经结束，执行结果仍未知。不要手工把状态改回空闲，也不要自动重发写命令。枚举中虽然有 `CMD_RESET_FAULT`，当前 `validateCommand` 会拒绝大于 `CMD_RESET_STATS` 的命令。Robot 的故障复位走驱动状态管理。

<a id="backends"></a>
## 5. 三种后端如何提供同一个接口

| 能力 | ECM | IgH | MuJoCo |
|---|---|---|---|
| `backend_type` | 1 | 2 | 0，ABI 未给 MuJoCo 分配专用枚举，不能仅靠 0 识别 |
| 周期来源 | SDK Job Task 的定时事件 | 单调时钟绝对期限 | 物理步进后按剩余时间等待 |
| 总线与从站 | 真实 EtherCAT，SDK 授权结果 | 真实 EtherCAT，`is_authorized` 固定为真 | 虚拟 OP 和模拟从站 |
| 通过 SHM 请求总线状态切换 | 声明支持 | 未开放 | 未开放 |
| SHM 命令 | 统计复位、受限 SDO 读写 | 统计复位 | 统计复位 |
| 状态解释 | 按 SDK 有效位解释，当前不提供有效 WKC | 链路、响应数、双域工作计数。DC 实测锁定和偏差不能据空值判好 | 在线数和虚拟 AL，不测物理链路、WKC 或 DC |

读取诊断先看 `status_valid`、从站 `info_valid/runtime_valid`。未采集的 0 值不表示实测正常。WKC 是 EtherCAT 工作计数器，DC 是分布式时钟。IgH 在初始化时使用 SDO 与通过公共邮箱提供外部 SDO 是两件事。

### 5.1 ECM

- **启动**　`Main/Common/Linux/EcDemoMain.cpp` 在实时初始化前调用 `LoadEcConfig`。支持 `--config 文件` 或 `--config=文件`，省略时相对可执行文件目录找 `../config/config.yaml`。根级只允许 `master`。`eni` 必需，`eni/log` 的相对路径按 YAML 目录解析。
- **配置含义**　`id` 选择 IPC，`instance` 是从 1 开始的网卡实例，`cpuidx` 省略时随 ID，三者含义不同。`cycle` 为 µs，`duration` 为 ms，0 表示持续运行。核对 `link` 对应驱动、`dcmmode`、`license`、`state` 和 `command_timeout_ms`。`sp`、`mbxsrv` 有值时才请求对应服务。`maxbusslaves` 只影响 SDK 预留。解析器接受 `interrupt`，当前运行代码要求 `polling`。
- **过程映像**　`Main/ECM/EcDemoApp.cpp` 将 SHM 输入、输出区注册成 SDK 的 PD memory provider。`EcShmV2.cpp` 按从站物理位置映射描述，取 SDK 变量名最后一个点后的短名，把位偏移转成字节。发布 ready 后仍有主站状态切换过程。
- **周期**　`EcMasterJobTask` 等待事件，更新心跳和周期统计，收帧，处理状态和周期工作，发周期帧，处理定时器与非周期通信，再通知。收到通知仍需看总线和轴状态。
- **维护**　后台线程负责诊断和命令，SDO 需要主站及目标从站都处于 PREOP，拒写 `0x1400–0x1FFF`。维护前先退出正常控制流程，切勿在 OP 控制中尝试通过该通道重配 PDO。

### 5.2 IgH

- **启动**　`src/runtime_options.cpp` 要求 `--config 文件`。实际优先级为显式 CLI、启动 YAML、ENI 默认、程序默认。`id` 同时选择系统 IgH 主站和共享内存 ID，`cycle` 至少 1000 µs。`--master-id`、`--period-us`、`--cpu`、`--dc` 等参数可能使实际运行值偏离文件。
- **两种入口**　独立主站支持顶层 `eni` 引用 XML 的 YAML，可省略 `version`，提供时必须是 1。另一种是 `version: 1` 和内联 `slaves`。ENI 与内联从站互斥，旧 `master.master_id/period_us/cpu` 与顶层启动参数不能混搭。`--config` 不直接读 XML。
- **激活前**　`src/ethercat_master.cpp` 申请主站、等稳定 PREOP，核对 SII 身份，建立输入和输出两个 domain，配置 PDO、DC、初始化命令并读回。ENI 以 `AutoIncAddr` 确定顺序，内联 ID 从 0 连续。内联空 entries 可触发发现并写回 YAML，联调使用独立工程副本。ENI 模式不做这种写回。
- **启动门槛**　`src/main.cpp` 发布 ready 早于业务就绪。`CyclicTask::run` 启动期维护状态和心跳。链路、响应数量、所有从站 OP 及双域 WC 连续健康 5 次，执行 PDO 分配与映射读回，再连续健康 5 次才进入业务循环。此前不消费 App 目标，也不向 App 发正常周期通知。
- **稳态**　receive/process → 输入域复制到 SHM → SHM 输出复制到输出域 → 更新状态与心跳 → queue/DC/send → 通知。超期跳过错过的周期。`summarizeBusState` 只有在链路、响应数量及所有配置从站的在线与 AL 状态一致时发布共同 AL，否则返回 0。WC 另判，异常计数不等于自动停车。

### 5.3 MuJoCo

- **仿真器启动文件**　`src/main.cpp` 使用 `--config 文件`，参数和值以空格分开。根级 `model` 指向 MJCF 或 URDF，旧字段 `urdf` 与其二选一。`hardware_config` 省略时找模型同目录的 `hardware_config.yaml`，建议明确指定。`duration_sec: -1` 持续运行，0 仍会创建 IPC。`visualize: true` 要求带窗口构建。
- **模型绑定**　`MujocoSimulator` 按 `joint_name` 查找 hinge 或 slide 关节及直接作用于该关节的唯一 actuator。虚拟从站依 driver、ft_sensor、io 分组发布，同组按配置顺序。App 用 `drive.id` 直接索引 `slaves[]`，所以要核对发布位置，不能只看元数据中的 ID。
- **一步仿真**　读 RxPDO → 更新 `Cia402Sim` → `applyControl` → `mj_step` → 写 TxPDO 与时间戳 → 更新统计并通知。模型步长按 `cycle_time_us / 1e6` 设置，实际墙钟调度还受主机负载影响。窗口负责显示与交互。
- **边界**　驱动模拟器实现 CSP、CSV、CST 等处理，当前模板使用模拟 PDO 索引，未提供真实模式显示 `0x6061`。App 在仿真 CSP 校验处允许缺失该反馈，不能据此推断 App 的 CST 或阻抗切换可用。力传感器和 IO 的虚拟输入为零，不能据此验收实机信号。

<a id="configuration"></a>
## 6. 从配置文件推导实际运行参数

### 6.1 默认 Talon 入口

以下路径相对 App。先读 [`config/app.yaml`](../../config/app.yaml)，接着按选择器打开文件。当前 [`user.yaml`](../../config/user.yaml) 是空映射。控制与诊断服务的源码配置均监听 `0.0.0.0`，本机调试可按第 9 节将两者分别改为回环地址。直接启动默认入口会尝试连接 **ECM、ID 0、周期 1000 µs** 所描述的后端，不会启动仿真。

```text
config/app.yaml                       schema_version: 1
├─ robot_config → robots/talon/robot.yaml
│  ├─ urdf → robot.urdf               base_link → link_7
│  ├─ hardware_config → hardware.yaml  7 个 driver
│  ├─ master_type → ecm
│  └─ master_config → ecm.yaml → master.eni → eni7.xml
├─ device_config → devices/talon_001/device.yaml
│  ├─ expected_robot → talon / "1.0.0"
│  ├─ tool_config、tool_install → null
│  └─ calibration_files → 当前均为 null
├─ user_config → user.yaml
├─ scripts → scripts/                 web_root → ../web/
├─ tool_library → tools/              logging.directory → ../logs/
└─ http_host、http_port、http_control_ttl_seconds、diagnostics
```

### 6.2 组合顺序与覆盖规则

依据 [`AppConfig::load`](../../src/app_config.cpp) 及 [`config/README.md`](../../config/README.md)。重点查看 `softwareKeys`、`robotKeys`、`deviceKeys`、`masterConfig`、`hardwareConfig`、`calibrationContext` 和 `validateResources`。

| 层 | 负责什么 | 典型误用 |
|---|---|---|
| `app.yaml` | 运行软件、目录、服务、日志、型号/设备选择器和可选的一个 `user_config` | 未传 `--config` 时误以为当前工作目录下的文件生效 |
| `robots/<型号>/robot.yaml` | 型号、包版本、URDF 链、硬件、后端及伺服参数，可选 `impedance_config` | 改了主站类型，沿用另一类后端的主站文件 |
| `hardware.yaml` | `hardware` 序列描述 driver、ft_sensor、io 及其通道 | 以为列表顺序必然等于模型轴序，或以为单轴差量会自动并入数组 |
| `devices/<设备>/device.yaml` | 设备 ID、期望型号和包版本、安装关系、标定结果文件 | 复制了另一个设备的实测零点、负载、TCP 或安装上下文 |
| `tools/<工具>/tool.yaml` | 工具包身份、模型和局部 TCP | 把安装变换和工具尖端偏置合并两次 |
| 入口指定的 `user.yaml` | 顶层仅 `software`、`robot`、`device`、`tool`。可通过 `software` 换型号和设备选择器，通过 `robot.master` 覆盖主站参数 | 在这里再套一层 `user_config`，或覆盖不允许改的设备身份 |
| 显式命令行参数 | `--http_host`、`--http_port`、`--http_control_ttl_seconds` | 以为控制服务的地址、端口会同步改诊断或 UDP |

优先级从低到高为内置默认值、基础配置、所选用户差量、显式 HTTP 参数。先解析差量中自带的路径，再合并选择器，加载最终选中的型号与设备。**每条相对路径按声明它的 YAML 所在目录解析**。映射按键合并，序列整体替换。即使通过 `robot.hardware` 提供整个数组，仍需有效的 `hardware_config` 源文件。未知字段会被相应的白名单拒绝。

未声明 `schema_version` 且同时没有 `robot_config` 和 `device_config` 的入口会进入 `loadLegacy`。旧格式与组合配置的绑定、工具加载、快照及导出行为有别。新工程使用 `schema_version: 1`。主站 YAML 的 `version`、SHM ABI、伺服协议版本、软件版本和型号包版本彼此独立。

### 6.3 哪个进程消费哪份 YAML

| 后端 | App 读取的 `robot.master_config` | `--export_config` 产生的主站文件 | 独立进程实际入口 |
|---|---|---|---|
| ECM | 根为 `master`，含 `eni`，使用具名枚举 | `ecm.yaml` 及供历史消费者的 `ecm-legacy.yaml` | 当前 ECM 使用嵌套的 `ecm.yaml`。现场核实授权、网卡、周期和 ENI 实际路径 |
| IgH | `version: 2`、`master` 和根级非空 `slaves` 描述 | `igh.yaml`，仍为 v2 | 另备顶层 `eni` 入口或内联 v1 文件。App 的 `state_timeout_ms` 与独立 IgH 的 `op_timeout_ms` 等字段不同，不能只改版本号 |
| MuJoCo | 根为 `master`，仅 `id`、`cycle`、`state: op` | `mujoco.yaml`，仍只有连接参数 | 另备含 `model`、`hardware_config`、`ecat_id`、`cycle_time_us` 等根字段的仿真器文件 |

三条链路都要满足 `robot.ecat_id = master.id = 运行后端 ID` 和 `master.cycle = SHM dt`。App 验证配置内 ID 和运行周期，但选择 `master_type` 不能代替核实所接实例的 `backend_type`、拓扑和 PDO。切换后端时同时改类型、文件、ID 及周期。**绝不可为了连通而把实机 ID 标为仿真**，仿真分支会改变部分模式反馈检查。

导出目录中的 `effective.yaml` 用于复核，包含 `software/robot/device/tool/snapshot`，记录版本、来源、覆盖字段和标定上下文。`master_parameters_applied: false` 表示没有向外部主站下发参数。快照对 ECM 授权字段脱敏，写入模式为 0444。独立主站文件模式为 0600，可能含现场授权值，不能作为公开附件。导出不打包模型、ENI、网格、前端与脚本。换机部署重新核对解析后的绝对路径。运行期设置变更也不会重写这份启动快照。

### 6.4 从一根轴追到一个 PDO

以 [Talon `joint_1`](../../config/robots/talon/hardware.yaml) 为例。`Model::GetJointNames` 给出模型轴序，`JointBinding` 按 `joint_name` 把模型索引 0 绑定到 `drive.id=0`。`Hardware::buildPDOCache` 在 SHM `slaves[0]` 中按方向与精确短名查找变量，构造类型化的 [`PdoEntry`](../../src/pdo_entry.hpp)。循环中按缓存索引访问。以下是该组配置与消费端的例子，不是所有设备的固定字典。

| 方向 | 配置字段或固定查找名 | Talon 名称 | App 类型 |
|---|---|---|---|
| IN | `status_word` | `Status word` | `uint16_t` |
| IN | `position_actual_value`、`velocity_actual_value` | `Position actual value`、`Velocity actual value` | `int32_t` |
| IN | `torque_actual_value`、`load_torque_value` | `Torque actual value`、`Analog Input 1` | `int16_t` |
| IN | `secondary_position_value` | `Auxiliary position actual value` | `int32_t` |
| IN | 硬件层固定查询模式反馈 | `Mode of operation display` | `int8_t`，有对象索引时核对 `0x6061:00` |
| OUT | `control_word`、`mode_of_operation` | `Control word`、`Mode of operation` | `uint16_t`、`int8_t` |
| OUT | `target_position`、`target_velocity`、`target_torque` | `Target Position`、`Target Velocity`、`Target Torque` | `int32_t`、`int32_t`、`int16_t` |

**单位换算**　旋转关节位置为 rad，移动关节为 m，速度按相应单位每秒。以 [`hardware.cpp`](../../src/hardware.cpp) 中的 `cntToUnit`、`unitToCnt`、`GetJointVelocity`、`GetJointTorque`、`GetJointLoadTorque` 为准。

```text
位置       q   = (raw_pos - offset_pos_cnt) / (pos_per_unit × ratio)
位置目标   cnt = round(q_cmd × pos_per_unit × ratio) + offset_pos_cnt
速度       dq  = raw_vel / (vel_per_unit × ratio)
驱动力矩   tau = raw_torque / torque_per_unit
```

写位置还检查有限值、工程限位、整数范围和可表示的边界计数。速度不减位置零偏，`vel_per_unit` 缺省随 `pos_per_unit`。负载力矩由 `torque_source` 决定，可能来自 `load_torque_value` 或辅助位置通道，按 `load_torque_per_unit` 或 `sensor_torque` 标定处理。不要把驱动力矩直接当传感器实测值。MuJoCo 仿真也要使用相同的符号、比例、偏置和有效硬件参数，不能沿用旧 `cnt_per_unit` 字段。

**轴序与耦合**　批量关节向量按模型顺序。底层 `GetJointPosition(id)` 等按驱动 ID，`GetJointSensorTorque(model_index)` 另按模型索引。运行快照的关节 id 是零基模型序号，`GetJointInfo` 给出驱动配置 ID，跨表按关节名和绑定关联。URDF mimic 的关系为 `q_follower = multiplier × q_source + offset`。被动随动关节没有单独驱动槽，有驱动的随动关节保留槽但不增加独立自由度。位置耦合先在工程单位下完成，再各自换算编码器计数。不能把位置耦合规则直接套在力矩指令上。

### 6.5 工具、坐标系和设备实测值

- `device.expected_robot.name/package_version` 必须与型号一致。有工具时，`tool_config` 指向工具目录下的 `tool.yaml`，`tool_install.parent_link` 当前必须等于 `robot.tip_link`。包工具按 `T_base_tcp = T_base_flange × T_flange_mount × T_mount_tcp` 组合。安装由设备描述，TCP 由工具或设备标定提供。
- `joint_zero` 结果按关节名覆盖 `offset_pos_cnt`。`payload` 提供质量和质心。`tool_tcp` 标定在工具包与用户工具差量之后生效。`device.calibration` 参数差量需要对应的结果文件。检查设备、型号、匹配的工具与安装上下文。当前 `kinematics`、`dynamics` 的非空 NPZ 引用会被拒绝，关节阻抗的 `impedance_config` 是另一条加载路径。
- 显式无工具时 `tool_install`、负载和工具 TCP 文件引用都应为空，附加载荷取零。选择工具但没有负载标定时不能假设存在已知负载。切换工具和更新负载是分开的操作。
- 组合启动通过 `FrameRegistry::initializePackage` 初始化所选工具，不能依赖 legacy 路径自动回读设备目录的 `frames.yaml`。`GetTcpPose` 空名称用活动工具，无工具时为法兰。`Robot::MoveL` 的显式工具名会触发目标转法兰，空工具名按法兰处理。TOOL 点动使用活动 TCP，伺服启动时冻结偏置。
- 修改工具状态前确认不在 RCI 且处于 `IDLE` 或 `STOPPED`。六点标定的前四点估计 TCP，后两点确定方向，姿态、误差和退化检查见 [`tool_calibration.cpp`](../../src/tool_calibration.cpp)。计算结果、保存、激活与下一次启动选择分别验证。

<a id="resources"></a>
## 7. 从 rocos-resources 复用机器人资源

该仓库独立维护型号和工程素材。运行进程只访问配置指向的文件。更新资源仓库不会自动替换 App 或 MuJoCo 已部署的副本。若直接引用工作区中的资源文件，它们就成为该次启动的文件依赖。部署应使用有明确版本的独立副本。

```bash
# 在 rocos-resources 根目录执行，仅核对索引和列出资源入口
python3 -B scripts/generate_manifest.py --check
python3 - <<'PY'
import json
from pathlib import Path
index = json.loads(Path("manifest.json").read_text())
for item in index["resources"]:
    print(item["type"], item["path"], item["entrypoint"])
PY
```

1. **选型号**　根据 `resources[].entrypoint` 找 `config/robots/<型号>/robot.yaml`。当前包括 `gsr`、`talon`、`rcm` 和 `techsoft_tb6_r3`。核对型号、版本、链端和自由度。用 `files[]` 的路径、大小和 SHA-256 核查副本，保留来源与许可证。
2. **保留相对目录**　连同 URDF、视觉/碰撞网格、硬件 YAML 及所需 ENI、MJCF、主站文件一起复制。保留大小写和 `package://` 所引用的层次。型号文件可以复用，设备目录的 ID、序列号、安装和实测记录按设备管理，不覆盖现场标定。
3. **配设备和工具**　检查 `config/devices/` 的设备清单与 `identification/` 内所选批次。需要工具时配套复制 `config/tools/` 下的完整工具包，如 `demo_gripper` 或 `robotiq_2f85`。设置入口的 `robot_config`、`device_config`，检查脚本、日志和 `web_root`。资源库不提供 App 网站。
4. **逐层验证**　先做配置与导出检查，再核对 ENI 或仿真模型、PDO、驱动位置、关节单位和零位，最后验证 Viz。将现场部署记录关联到资源提交和配置快照，保留可回退副本。

| 当前可复现的差异 | 处理 |
|---|---|
| App 保留 `config/app_rcm.yaml`，本次检出缺其引用的 `robots/rcm`、`devices/rcm_sim` | 用资源仓库对应的两套目录或选择器，配 App 的脚本和网页。实测可通过八轴静态绑定，但 `joint_1`、`joint_3` 缺速度反馈映射，运行前必须补齐并核对后端 |
| 资源库 `config/app_tech6.yaml` 引用的 `devices/techsoft_tb6_r3_001/device.yaml` 当前缺失 | 先准备真实设备清单，不能仅凭有型号目录认定可启动 |
| 当前 App 内置 Talon GLB 为 Y-up，资源库同名分件为 Z-up，当前 Viz 按局部 Z-up 直接加载 | 使用同代 URDF 和分件，断开重连刷新模型缓存。对照零位、关节轴与 STL，不用修改关节零偏来补偿显示旋转 |
| App 和资源库的 Talon `igh.yaml` 是独立主站的扁平 ENI 模板 | 不能用作 App 的 v2 文档。其 `eni: robots/talon/eni7.xml` 在型号目录下会重复拼路径，按实际相对位置调整，如同目录用 `eni7.xml` |

<a id="build"></a>
## 8. 构建与离线检查

### 8.1 先确认版本，再选验证范围

下列命令均从对应仓库根目录运行。已有工作树先用 `git status --short`、`git submodule status` 查看本地修改。子模块行首 `-` 表示未初始化，`+` 表示当前检出与父仓库固定提交不同。仅在新克隆或确认可更新的工作树执行初始化命令。要保留已有子模块修改时，另用干净副本验证。

**App**　Linux x86_64、C++17、CMake。预设需要 CMake 3.21+ 和 Ninja。根构建查找 Boost、yaml-cpp、Eigen3、线程、LibArchive、OpenSSL、精确版本的 Pinocchio 3.9.0，并链接 tinyxml2 等库。`pin_ik` 按 App 的 `cmake/pin_ik.cmake` 构建，复用仓库中的 NLopt。先确认新版依赖，不要只按历史 README 的软件包列表安装。

```bash
# rocos-app，新克隆且尚未准备 Pinocchio 时执行
git submodule update --init 3rdparty/rocos-shm 3rdparty/pinocchio 3rdparty/pin_ik
bash cmake/build_pinocchio.sh build
cmake --preset release -DCMAKE_PREFIX_PATH="$PWD/build/deps/prefix"
cmake --build --preset release --target rocosAppMain math_types_test move_joint_test --parallel 2
ctest --test-dir build/release -R '^(math_types_test|move_joint_test)$' --output-on-failure
```

已有可发现的 Pinocchio 3.9.0 时可省略依赖构建，使用对应前缀。使用上面生成的依赖时，非预设构建可用 `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$PWD/build/deps/prefix"`，此时可执行文件在 `build/bin/`。不要混用旧二进制、生成头文件和新源码的版本结论。

```bash
# rocos-app，仅离线读取源码配置，导出到新目录
APP="$PWD/build/release/bin/rocosAppMain"
OUT=$(mktemp -d)
"$APP" --config="$PWD/config/app.yaml" --check_config
"$APP" --config="$PWD/config/app.yaml" --export_config="$OUT"
ls -l "$OUT"
```

预期打印 `Configuration validated` 并返回 0。默认 Talon 的输出为 `effective.yaml`、`ecm.yaml`、`ecm-legacy.yaml`。仅审阅需要的字段，不在日志或聊天中粘贴完整主站文件。`--check_config` 不读真实 PDO，不确认 ENI 与轴数匹配，也不检查所有网格是否可渲染。

**SHM**　头文件直接由消费者编译。仅需验证 ABI 或构建监视工具时才独立构建。IPC 测试要求本机允许 POSIX 共享内存及信号量，使用进程派生的测试 ID。

```bash
# rocos-shm
cmake --preset release
cmake --build --preset release --target rocos_shm_test shm_web_server --parallel 2
ctest --test-dir build/release -R '^rocos_shm_v2$' --output-on-failure
```

**ECM**　准备固定 SHM 子模块、yaml-cpp、SDK 与匹配 Linux 内核头文件、GNU make。配置阶段就会检查 `atemsys` 构建条件。以下只构建用户态目标并运行配置解析测试，不安装驱动、不启动主站。

```bash
# rocos-ecm
git submodule update --init 3rdparty/rocos-shm
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target rocos_ecm config_test --parallel 2
ctest --test-dir build -R '^config_test$' --output-on-failure
```

**IgH**　无设备构建需要 yaml-cpp、LibXml2、线程和 SHM。要生成实际主站程序，另用 `build-master`，启用 `ROCOS_IGH_BUILD_MASTER=ON` 并准备 `ecrt.h`、`libethercat`。

```bash
# rocos-igh
git submodule update --init 3rdparty/rocos-shm
cmake -S . -B build-offline -DROCOS_IGH_BUILD_MASTER=OFF -DBUILD_TESTING=ON
cmake --build build-offline --target pdo_config_test eni_config_test runtime_options_test process_data_layout_test --parallel 2
ctest --test-dir build-offline -R '^(pdo_config|eni_config|runtime_options|process_data_layout)$' --output-on-failure

# 以下两行仅在已安装 IgH 开发依赖的构建机执行
cmake -S . -B build-master -DROCOS_IGH_BUILD_MASTER=ON
cmake --build build-master --target rocos_igh_master --parallel 2
```

**MuJoCo**　注意子模块路径是 `third_party`。下面使用无窗口预设。测试在临时 ID 上建立模拟 IPC，包含 Talon 模型和虚拟 CSP 检查，不需要真实主站。

```bash
# rocos-mujoco
git submodule update --init third_party/rocos-shm
cmake --preset linux-headless -DBUILD_TESTING=ON
cmake --build --preset linux-headless --target rocos_mujoco_sim mujoco_shm_test --parallel 2
ctest --test-dir build/headless -R '^mujoco_shm_v2$' --output-on-failure
```

带可视化窗口可改用 `linux-release`，配置 GLFW/OpenGL，产物在 `build/linux-release/bin/`，同时检查仿真 YAML 的 `visualize`。Viz 的构建见[第 11 节](#viz)。

### 8.2 选择测试的边界

先看 `ctest --test-dir <构建目录> -N` 和相应测试源码，再筛选。测试名中的 `unit`、`test` 或 `check` 不能证明无副作用。

- App 的数学和纯轨迹测试可作为第一步。`app_config_test` 含 RCM 资源相关用例，须留意当前检出缺少的文件。Lua、Robot、硬件和在线客户端测试中有会使能或发运动的用例。
- ECM 的 `unit_test` 会连接 ID 0 并请求统计复位，`ecm_test` 会连接 ID 1 并循环写使能和速度，`shm_test` 涉及固定 ID。不要在未知现场环境直接运行全量 CTest。
- `shm_adapter_test`、`rocos_shm_v2` 和 `mujoco_shm_v2` 等需要 IPC 权限。新测试使用与现场隔离的 ID，并验证资源归属及退出清理。对硬件主站不要用实际启动命令代替配置检查。

<a id="simulation"></a>
## 9. 用 Talon 无头仿真验证未使能 IDLE

目标是验证 **模型 → 仿真 IPC → App 绑定 → 下使能复位 → 服务就绪**，不发送上使能、点动、轨迹或伺服命令。前置条件为已构建第 8 节的 App 和 MuJoCo，源码目录互为同级。示例以 App 中的 Talon 场景和硬件文件作为共同输入，避免两个仓库各取一份不同的参数。

### 9.1 只生成配置并离线核对

在 App 根目录执行。选用未占用的测试 ID 和回环端口。若检测到同 ID 的旧对象，换新 ID 并重新生成，不清理他人的映射。示例把 `HOME` 指向临时目录，避免覆盖同名设备的启动快照。

```bash
ROOT="$PWD"
TALON="$ROOT/config/robots/talon"
APP="$ROOT/build/release/bin/rocosAppMain"
MJ="$ROOT/../rocos-mujoco/build/headless/bin/rocos_mujoco_sim"
SIM=$(mktemp -d)
BUS_ID=$((100000000 + $$))
printf 'SIM=%s\nBUS_ID=%s\n' "$SIM" "$BUS_ID"

cat > "$SIM/app.yaml" <<EOF
schema_version: 1
robot_config: "$TALON/robot.yaml"
device_config: "$ROOT/config/devices/talon_001/device.yaml"
user_config: user.yaml
scripts: "$ROOT/config/scripts"
web_root: "$ROOT/web"
tool_library: "$ROOT/config/tools"
http_host: 127.0.0.1
http_port: 18080
diagnostics: {host: 127.0.0.1, port: 18082}
logging: {directory: ./logs}
EOF

cat > "$SIM/user.yaml" <<EOF
robot:
  master_type: mujoco
  master_config: master-sim.yaml
  ecat_id: $BUS_ID
EOF

cat > "$SIM/master-sim.yaml" <<EOF
master: {id: $BUS_ID, cycle: 1000, state: op}
EOF

cat > "$SIM/simulator.yaml" <<EOF
model: "$TALON/mjcf/scene.xml"
hardware_config: "$TALON/hardware.yaml"
ecat_id: $BUS_ID
cycle_time_us: 1000
duration_sec: 60
visualize: false
EOF

HOME="$SIM" "$APP" --config="$SIM/app.yaml" --check_config
HOME="$SIM" "$APP" --config="$SIM/app.yaml" --export_config="$SIM/export"
cat "$SIM/export/mujoco.yaml"
```

两条命令都需成功。核对 `export/effective.yaml` 中 `robot.master_type=mujoco`、七个驱动、所选资源路径及 ID。`export/mujoco.yaml` 应只有 `master` 映射。把它传给仿真器会缺少模型，把 `simulator.yaml` 传给 App 的 `master_config` 会遇到未知字段。

### 9.2 仅在独立仿真环境运行

下列步骤在**同一个 Bash 会话**依次执行，复用上一小节的路径。先确认 18080、18082 没有冲突。后端仅运行 60 秒仿真时间，若过期请重新执行完整准备流程。不要在同一 ID 上并行启动第二个后端。

```bash
# 第一步，只启动无头仿真器
SIM_PID=''
if compgen -G "/dev/shm/*_v2_$BUS_ID*" >/dev/null; then
    echo "测试 ID 已有共享对象，停止本次检查"
else
    stdbuf -oL "$MJ" --config "$SIM/simulator.yaml" >"$SIM/sim.log" 2>&1 &
    SIM_PID=$!
    printf 'sim pid=%s, log=%s\n' "$SIM_PID" "$SIM/sim.log"
fi
```

在 `sim.log` 中确认七个驱动、预期 ID、`MujocoSimulator initialized` 和 `Simulation running`，同时确认进程存活。若启动失败、ID 冲突或端口被占用，不继续启动 App。以下只给本次启动的 App 设置短时运行窗口。

```bash
# 第二步，确认上一步的当前实例就绪后再执行
if test -n "$SIM_PID" && kill -0 "$SIM_PID" &&
   grep -q 'Simulation running' "$SIM/sim.log" &&
   test -e "/dev/shm/ecm_v2_$BUS_ID"; then
    HOME="$SIM" timeout --preserve-status --signal=TERM 5s \
        "$APP" --config="$SIM/app.yaml"
else
    echo "本次仿真未就绪，未启动 App"
fi
# App 已退出后，让本次有时限的仿真器自行结束
if test -n "$SIM_PID"; then wait "$SIM_PID"; fi
```

**通过条件**　App 日志出现 `model_index_to_drive_id=[0, 1, 2, 3, 4, 5, 6]`、`remaining disabled in IDLE` 及回环地址的控制和诊断监听信息。确认没有 `ERROR_STATE`、周期不匹配或 PDO 失败。App 应先退出，仿真器结束时释放相应对象。即使进程退出码为 0，也要核对日志。需要持续交互时，另行准备独立测试环境，将 `duration_sec` 改为 -1 并分别管理两进程，不使用该短时退出逻辑。

<a id="hardware"></a>
## 10. 实机部署顺序与检查点

**以下是实机启动入口，执行会访问总线。** 只在已明确准备好的设备、专用网卡、驱动、实时环境和现场操作条件下使用。App 正常初始化包含控制字和目标预置。仅审查配置时停在第 8 节。

1. **确认工程**　记录设备身份、资源版本、预期轴数与顺序、减速比和零偏、关节限位、ENI 或 PDO 配置、网卡实例、周期、CPU、DC、授权、后端 ID 与 App 选择器。确认没有其他写客户端或正在使用该网卡的主站。
2. **只启动一种主站**　分别在对应仓库根目录选择下表的一条。ECM 的 `scripts/initECM.sh.in` 及 systemd 模板涉及 PCI 网卡解绑，不能在未确认设备的机器上把服务启动当作探测命令。
3. **先观察**　核对主站实际加载的文件路径、从站身份与在线数、共同 AL 状态、周期和有效诊断。IgH 要等启动检查完整通过。可在此阶段使用 SHM Web 默认只读模式。
4. **启动匹配的 App**　确认启动快照对应本次工程，核对日志、周期及 `IDLE`。控制服务或诊断服务单独可访问都不足以证明初始化成功。
5. **再连接操作端**　确认持权者、RCI 和脚本状态，检查关节方向、静止反馈、工具和模型零位。上使能和运动属于另行确认的设备操作，不是本指南的验证步骤。
6. **正常停机**　先停止任务与外控并确认完成，确认驱动下使能，释放会话，退出 App 和其他写客户端，最后停主站。故障时优先遵循现场处置流程，不依赖远程 HTTP 或进程退出替代硬件保护。

| 执行位置 | 入口示例，绝对路径须替换为已核对的现场文件 |
|---|---|
| `rocos-ecm` | `./build/bin/rocos_ecm --config /path/to/export/ecm.yaml` |
| `rocos-igh` | `./build-master/rocos_igh_master --config /path/to/igh-runtime.yaml` |
| `rocos-shm`，可选只读观察 | `./build/release/tools/shm_web/shm_web_server --master-id 0 --host 127.0.0.1 --port 8484`，把 0 换成实际 ID。`--demo` 会自建后端，不能用于连接现场。不要在 App 写入时打开写会话 |
| `rocos-app` | `./build/release/bin/rocosAppMain --config=/path/to/site/app.yaml` |

### 10.1 IgH 工程的交叉检查示例

独立主站可使用如下结构。该文件只负责独立 IgH 启动，需要同目录下实际匹配的 ENI。App 侧另准备与它描述同一总线的 v2 文档，参照 `src/app_config.cpp` 中 `masterConfig` 和 `test/app_config_test.cc` 中的格式用例。不要将单从站测试夹具当成 Talon 工程。

```yaml
eni: eni7.xml
id: 0
cycle: 1000
cpuidx: null
preop_timeout_ms: 10000
op_timeout_ms: 60000
pdo_config_attempts: 5
```

本次用独立 `loadPdoConfig` 解析 App 的 Talon `eni7.xml` 引用时得到七个从站，独立 IgH 自带 `config/igh.yaml` 引用的 `eni.xml` 只有一个。解析成功仍要核对 SII、DC 参考、从站顺序、实际 PDO 分配和映射。若使用内联示例，`config/talon_pdo.yaml` 的 `Status Word`、`Control Word` 与 App 的大小写不同，`Load Torque Value` 为 32 位，而当前 App Talon 读 `Analog Input 1` 的 16 位值。还需核对模式显示。`config/tc7_pdo.yaml` 中的 1 位 GPIO 不能直接用现有 ABI 映射。

<a id="viz"></a>
## 11. Viz、操作界面与诊断

### 11.1 开发和部署

```bash
# rocos-viz，使用 package.json 约定的 Node ^20.19.0 或 >=22.12.0
npm ci
npm run test:scene
npm run build
```

`npm ci` 会按锁文件重建依赖目录。另有 `test:control`、`test:script`、`test:teach` 和 Playwright `test:ui`。检查测试连接目标和接口依据后再选择执行。开发模式另行启动，Vite 监听所有网卡并打开浏览器。

```bash
# 指向默认服务端口。第 9 节的临时示例使用 18080 / 18082
ROBOT_HOST=127.0.0.1 ROBOT_PORT=8080 DIAGNOSTICS_PORT=8082 VITE_PORT=5173 npm run dev
```

- `vite.config.ts` 将 `/api/logs` 转向诊断，`/api` 和 `/ws` 转向控制服务。浏览器通常打开 `http://localhost:5173`。`RobotApiClient` 对空地址或回环地址用页面同源，对显式远端主机直连指定端口。若通过 Vite 代理，修改浏览器里的回环端口不会改变开发服务器启动时的目标。
- 生产环境部署 `dist/` **内部文件**到实际 `web_root` 或独立站点。App 在 `/` 挂载该目录。两个仓库的 `packaging/build_deb.py` 分工是 App 创建 `/opt/rocos/web`，Viz 提供内容。App 已检入的 `web/` 不能用来判断当前 Viz 源码版本，修改界面应从 Viz 构建并核对部署后的资源哈希。
- `RobotLogClient` 仅在开发模式且目标为本地时使用同源代理，生产构建默认直连诊断端口 8082。改控制端口不会同步改它。反向代理需分别处理静态资源、控制请求、诊断请求和 SSE 流，并检查客户端实际生成的 URL。
- `useControllerSession` 在连接后检查 RCI 并可能自动申请控制权，持有时独立心跳续约。`useRciControl` 和 `connectionStore` 管理外控交接及普通写操作是否可用。**打开并连接 Viz 可能改变持权状态**。只需观察主站时优先使用 SHM 只读工具。

### 11.2 观察数据的来源

| 看到的内容 | 实现路径与边界 |
|---|---|
| 机器人状态和曲线 | `src/hooks/useRobotConnection.ts` 尝试 WebSocket，断开或 3 秒未连接后回退 HTTP。当前 App 源码未找到对应 WebSocket 状态服务。轮询定时为 20 ms，避免请求重叠，连续失败 10 次断开。不能从图表采样间隔推导后端控制周期 |
| 模型与姿态 | `src/core/ControllerModelCache.ts`、`UrdfMeshLoader.ts`、`src/scene/RobotModel.tsx`。经 App 取得活动 URDF 与网格，按关节名更新。支持 STL、OBJ、DAE、GLB/glTF。核对相对路径与大小写，模型切换后重新连接 |
| 编程、执行、预览 | `src/components/teach/Programming.tsx` 处理 Lua 和调试，`Execution.tsx` 的步骤演示由前端计时推进。`src/components/control/MotionCommandPanel.tsx` 的轨迹预览走 App 的 `PreviewMotion`，不会把真实主站切换成 MuJoCo |
| 诊断 | App `LogManager` 汇聚事件，实时生产者与格式化、存储分离。查询和 SSE 仅收集 warn 及以上，文件与控制台各按配置过滤。遇到 gap 或进程重启时结合文件和新会话游标恢复上下文 |
| 设备信息 | App [`robot_info_json.hpp`](../../src/robot_info_json.hpp) 仍有占位元数据，从站摘要来自驱动配置，不能据此判断扫描完整性。`Robot::getJointStatus` 当前固定返回 0，驱动状态须回到真实状态字和主站诊断核对 |

当前源码入口的日志目录为 `rocos-app/logs/`，文件和控制台阈值均为 info，单文件 50 MiB，最多 20 个文件，刷新间隔 1000 ms。诊断默认允许 4 个 SSE 客户端及 1 个并发下载。`server/urdf_server.py` 是演示服务，SHM Web 是总线诊断工具，均不能代替 App 的控制链验证。

<a id="diagnostics"></a>
## 12. 排障顺序

先记录 **时间、设备 ID、各仓提交与实际二进制版本、运行命令、有效配置、后端实例 ID、周期和首条错误**。在跨服务比对前统一时间单位，分享记录时去除授权值、凭据和不相关的设备数据。优先找第一处证据不成立的层，避免同时修改模型、主站与控制参数。

| 现象 | 先查 | 下一步 |
|---|---|---|
| CMake 缺 `worker_thread.cpp` 或 Pinocchio 版本不匹配 | `git submodule status`、`cmake/pin_ik.cmake`、`CMAKE_PREFIX_PATH` 和已有缓存 | 用匹配 Git 固定提交的干净副本重新配置，勿删除用户改动或从源码列表删文件以绕过 |
| 配置报路径、字段、类型错误 | `snapshot.source_files` 或报错指明的文件、选择器、差量路径的基准目录 | 比对消费者格式，检查重复键、未知字段、空值和序列替换。失败时没有新快照，避免误读旧文件 |
| ECM 报根映射错误，IgH 报 `version must be 1`，App 报 `unknown field eni/model` | [消费者矩阵](#configuration) | ECM 用嵌套导出，独立 IgH 另备运行文件，MuJoCo 区分连接和模型文件 |
| 主站未就绪、打不开 SHM、构造停在等待 | 真实 ID、同一 IPC 命名空间与权限、`ready`、`instance_id`、ABI、后端存活和周期通知 | 检查 IgH 启动验证是否结束、有无另一客户端消耗槽 8。不要盲目启动第二个 App |
| 周期不一致、掉周期或 `LostHeartbeat` | `master.cycle`、`GetDt`、`timestamp` 年龄、`heartbeat_mono_ns`、实际调度策略 | 分别检查后端运行、主站通知、控制进度和 UDP 命令新鲜度，不能统一靠放宽看门狗排障 |
| PDO 报宽度错误、反馈为零、复位停在错误态 | 从站物理位置、方向、精确短名、位宽、字节边界、模式显示、速度反馈 | 缺名可能产生未绑定项，类型宽度错误可在绑定时抛出。用 `ReadFeedbackSnapshot` 和 `VerifyCspState` 判断，不能只看单个 getter 返回的 0 |
| 轴错位、方向反、速度或力矩量级异常 | 模型轴序 → `joint_name` → 驱动 ID → 从站位置 → PDO → 变换及标定 | 核对 ratio 符号、角度/长度单位、pos/vel 两种比例、offset、负载来源与 mimic。先离线核对，避免试运动猜参数 |
| 服务在线却不能运动 | `ERROR_STATE`、`IDLE`、`STOPPED`、`PAUSED`、脚本、RCI、持权者与工作模式 | 查首个拒绝或规划错误。确认是否要求使能，避免自动接管、复位、上使能或重放请求 |
| Viz 能看到状态但没有日志、模型错位 | 实际诊断 URL、SSE 连接数、日志等级、活动 URDF、GLB 轴向和缓存 | 先独立确认 8082 的路由与配置，再核对所部署的 Viz 和资源版本 |
| 邮箱超时或一直 `BUSY` | 原命令 ID、实例、状态、截止时间、能力位和目标从站 AL | 未完成时收取原结果。未知结果先核实设备实际状态，不能当作写入失败直接重试 |

<a id="maintenance"></a>
## 13. 给 agent 的修改与验证入口

| 要改什么 | 首先追踪的代码 | 至少覆盖的证据 |
|---|---|---|
| 增加型号或适配设备 | 资源库清单 → App `app_config.cpp`、`model.cpp`、`joint_binding.cpp` → `hardware.cpp` → 后端 ENI/PDO 或 MJCF | 来源与许可、目录可解析、正反向轴映射、单位和限位、静态校验、仿真与显示分别验证 |
| 新增运动或改变插补 | [`MotionInterface`](../../src/motion_interface.hpp) → 具体 `move_*.cpp` → `Robot` 启动回调、停止与恢复 → `Executor` | 独立轨迹用例、已到位、拒绝、急变、结束与暂停停止。预览路径单独核对 |
| 修改控制器或切换模式 | [`ControllerInterface`](../../src/controller_interface.hpp) → `SetWorkMode` → `GenerateCmd/UpdateCmd` → `Hardware` | 启动反馈与首条目标连续性、所需 PDO、模式反馈、失败后恢复、停机路径。不能只注册类型名 |
| 改 FK、IK 或动力学 | [`ModelInterface`](../../src/model_interface.hpp)、`model.cpp`、`model_limits.cpp`、`cmake/pin_ik.cmake` | 轴序、参考系、FK 回代、mimic、限位、多解连续性、求解成本及失败路径 |
| 改控制协议、Lua、RCI 或前端 | 先刷新 Apifox 在线定义 → `robot_http_server.cpp`、`lua_script_engine.cpp`、`servo_type.hpp`、`librocos/`、Viz 客户端和状态管理 | 分清 HTTP 契约和 UDP 二进制协议，验证持权与丢权、交接、断线、乱序、超时和脚本互斥，显式记录在线定义与实现差异 |
| 改主站启动或过程映像 | ECM `EcConfig/EcDemoApp/EcShmV2` 或 IgH `runtime_options/pdo_config/eni_config/ethercat_master/cyclic_task`，再检查 App 的配置与导出 | 配置双向验证、物理顺序、字节对齐、状态有效位、就绪时序、错误退出。无真实总线时标注未验证 |
| 改公共内存定义 | SHM `abi.hpp → access.hpp → shared_memory_config.hpp`，随后复核四个消费者、Web 工具与子模块固定提交 | 布局与偏移断言、跨进程读写和不兼容拒绝、单写、超时、退出清理。ABI v1/v2 不兼容，布局不兼容时须协调版本、重编译和停机部署 |
| 改配置、日志或打包 | `AppConfig::load/validateResources/writeSnapshot/exportConfiguration`、`LogManager`、`packaging/` 与对应消费端 | 路径基准、差量覆盖、脱敏、导出再解析、安装目录与实际监听端口，验证错误配置也能明确失败 |

**任务交付时保留**　改动仓库与提交、实际使用的配置入口和覆盖项、执行过的命令及结果、未执行的设备或接口验证。只变更源文件，避免修改构建副本。若需提交，遵守对应仓库的 `AGENTS.md` 和版本维护流程。

<a id="evidence"></a>
## 14. 核对基线与验证记录

本表用于复核本次文档。以各仓库当前源码及其固定子模块为准，不代表这些二进制已经作为一套产品完成联合验收。

| 仓库 | 分支与提交 | 软件版本及来源 | 固定的 SHM 提交 |
|---|---|---|---|
| `rocos-app` | `v3@fedac35` | `3.2.0-rc.23`，`CMakeLists.txt` | `14618b7` |
| `rocos-ecm` | `v3@63f62b8` | `3.1.0-rc.11`，`CMakeLists.txt` | `efbdb1a` |
| `rocos-igh` | `v3@5cafe85` | `3.2.0-rc.3`，`VERSION` | `87c436c` |
| `rocos-shm` | `main@14618b7` | `2.0.0`，`CMakeLists.txt`，ABI 2 | 公共仓库自身 |
| `rocos-mujoco` | `v3@c6c0f14` | `3.0.4-rc.1`，`VERSION` | `87c436c` |
| `rocos-viz` | `v3@d39df3a` | `rocos-web 3.1.0-rc.12`，`package.json` | 不链接 |
| `rocos-resources` | `main@de34b0c` | `manifest.json` 资源索引格式 1，型号与工具各有包版本 | 不链接 |

本次 App 工作区的 `3rdparty/pin_ik` 实际为 `553fd1f`，父仓库固定 `92e2d56`，前者缺当前构建清单要求的 `src/worker_thread.cpp`。`3rdparty/rocos-shm` 实际为 `87c436c`，父仓库固定 `14618b7`。本次比较的三种 SHM 提交的 `include/` 内容一致。验证使用临时源码副本恢复父仓库固定提交，保留原工作区。原有 `build/` 中的旧产物未用于验证。

| 已执行的验证 | 观察结果 |
|---|---|
| Apifox 项目 `8387612`，主分支 `main` | 经 MCP 读取接口和模型，用官方 CLI 从同一项目重新导出 OpenAPI 3.0.1。82 条路径、88 个操作的方法与路径集合一致。按第 3 节范围检查 18 个操作，递归解析其引用的 18 个模型，核对关键行为。未向机器人发送接口请求 |
| 临时副本构建完整 `rocosAppMain`，使用系统 Pinocchio 3.9.0 和低优化编译参数 | 通过。`math_types_test`、`move_joint_test` 均通过。未作实时性能测量 |
| Talon 默认 ECM 和隔离 MuJoCo 的检查与导出，另检查资源库 RCM 和合成 IgH v2 配置 | 两份 Talon 工程均为七轴。RCM 可静态绑定八轴。单从站、SAFEOP 的 IgH v2 测试配置仍可与七轴模型一起通过静态检查，证明检查范围有限 |
| 负例 | App 自带缺资源的 RCM 入口、扁平 IgH 模板作 App 配置、仿真器文件作 App 连接配置均被拒绝 |
| 将 App 导出直接交给当前 ECM、IgH 的解析函数 | ECM 接受 `ecm.yaml` 并拒绝旧格式，IgH 拒绝 v2。另用 ENI 入口解析得到七个 Talon 从站。没有启动实际主站 |
| 主站、IPC 和模型测试 | ECM `config_test`、IgH `pdo_config/eni_config/runtime_options/process_data_layout`、SHM `rocos_shm_v2`、MuJoCo `mujoco_shm_v2` 通过 |
| 无头 MuJoCo + App 短时启动 | 使用独立 ID、临时 HOME、回环端口和 1000 µs 周期。Talon 七轴绑定并进入未使能 `IDLE`，控制与诊断监听启动，先退出 App 再由仿真器正常结束。未由 App 发出使能或运动请求 |
| Viz 和资源 | `npm run test:scene` 两项通过，资源库 `python3 -B scripts/generate_manifest.py --check` 通过。未联调完整浏览器控制流程 |

**未覆盖**　全量 HTTP 字段和错误分支的一致性测试、实机 EtherCAT 拓扑与时钟、驱动与传感器实际参数、使能后跟踪、阻抗交接、现场保护与整机实时验收。仿真和离线测试不能替代这些验证。
