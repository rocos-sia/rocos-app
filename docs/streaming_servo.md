# StreamingServo 单臂接入指南

**单臂 v4 内测，使用同机控制接口。** StreamingServo 通过现有 Hardware 和共享内存获取主站反馈并提交 CSP 位置指令。仿真与实机共用同一条伺服路径。本文记录本地实现，本次未核验或修改 Apifox 在线契约。

[单臂验证记录](streaming_servo_test_report.md)

## 依赖方向

`v4` 只构建单臂应用、控制库和通用 SDK。独立的 `dualarm` 分支通过安装包创建两个 `Robot`，应用层管理组凭据、7+7 轴报文、成对发布、提交确认、5 ms 对侧保护、启动回滚与联停。两套程序分别使用相同的控制库。禁止让两个应用同时绑定同一主站。

控制库的 `CommitGate` 允许组合应用在目标完整时放行一个序号。控制线程每周期检查取消条件，成功提交后通知应用。实现必须有界、无阻塞、无分配且不抛异常。单臂直接提交不创建 gate。`Channel::Reservation` 只在非实时线程使用，未提交的会话离开作用域自动停机。两次独立写入不构成原子提交。

## 适用场景

外部模型或遥操作进程以不固定间隔提交一个绝对关节目标，可选整组末速度。App 在现有 SERVOING 状态内使用独立的 StreamingServo 运动对象。目标输入不要求 1 kHz。每个新主站样本最多推进一次，仿真周期设为 1 ms。若外部需要逐周期控制，原 RCI v2 仍可使用。同一机械臂的 RCI、旧 UDP 伺服、Streaming 和 MoveJ 不能并发占用。

仅放行 position 工作模式和 CSP。首版不接入力矩、阻抗、笛卡尔目标、成段轨迹、跨机时钟、手节点或 LeRobot 采集。未修改关节和笛卡尔阻抗控制器、参数与测试预期。手臂外的设备需要各自的驱动周期与时间戳。

### 主站与安全边界

`robot.streaming.enabled` 默认关闭。启用后，配置加载和 `Robot::StartStreamingServo` 都不再限定主站类型。ECM 继续使用原来的 `master_type: ecm`、主站和驱动配置，按实机配置设置起步误差、速度、跟随误差和各项缩放。无需新增开关。主站类型必须如实配置，原有的硬件使能检查仍会区分是否为仿真。

- `rocosAppMain` 使用 `http_host` 监听 HTTP，命令行 `--http_host` 可覆盖 YAML。启用 Streaming 不再限制 HTTP 地址。Streaming UDP 仍只使用 `127.0.0.1`，控制权和会话时限保持不变。跨机开放 HTTP 时，状态读取和控制操作共用同一端口，应限制网段或来源。
- 使能前仍须通过 Hardware 的 CSP 检查。实机需要主站 OP、有效反馈、驱动状态字及实际模式显示（6061）。进入 Streaming 还要求 position、已使能、STOPPED、有效租约，且无脚本、RCI 或其他 Streaming 占用。
- 规划周期来自 `Hardware::GetDt()`。原有的起步一致性、关节限位、跟随误差、反馈新鲜度、输入断流制动及看门狗继续生效。
- `--check_config` 仅检查配置和资源，不连接实机。共享内存离线夹具和 MuJoCo 不验证现场驱动、总线时序或实体急停。双臂消费者须针对更新后的单臂库重新构建和验证。

## 从源码构建并安装到独立目录

从 v4 仓库根目录重新构建，旧安装包可能仍带有仿真限制。`PIN_PREFIX` 指向已安装的 Pinocchio 3.9.0。测试使用 Python 3.10+、PyYAML、NumPy 与单臂 MuJoCo 仿真器。

```bash
cmake --preset release -DCMAKE_PREFIX_PATH="$PIN_PREFIX"
export P="$PWD/build/v4-fresh"
scripts/install_streaming_v4.sh build/release "$P"
(cd "$P" && sha256sum -c SHA256SUMS)
build/release/bin/streaming_test
```

脚本要求新的安装目录。产物包含单臂入口、运行库、开发头文件、两个 CMake 包、回放工具及使用安装版 SDK 独立编译的客户端示例。系统依赖、Pinocchio 和仿真器另行准备。无双臂开关、模型或应用。单独部署控制库组件可用 `cmake --install build/release --prefix "$P" --component v4`。组合应用同时需要客户端 SDK，建议使用完整安装脚本。

```cmake
find_package(rocos_robot 4 CONFIG REQUIRED)
target_link_libraries(my_controller PRIVATE rocos::robot)
# 外部客户端只消费下面的 SDK
find_package(librocos CONFIG REQUIRED)
target_link_libraries(my_client PRIVATE librocos::librocos)
```

`librobot.so.4` 区分旧版未版本化动态库。当前 C++ 接口暴露了对象布局，未承诺跨版本二进制兼容。升级时使用新前缀、匹配的头文件和 SDK 重新构建消费者并复测。不要覆盖运行中或旧版程序的动态库。

### 最小闭环

```bash
export SIM="$PWD/../rocos-mujoco-v3/build/headless/bin/rocos_mujoco_sim"
python3 scripts/test_streaming_mujoco.py --sim-bin "$SIM" --app-build "$P" \
  --clients "$P/bin" --suite smoke --output build/check-single
```

脚本创建新输出目录、临时 HOME、随机未占用的非零总线和回环端口。先检查配置、模拟器子进程与共享内存、App 监听端口和在线状态，再使能本次隔离实例。结束时先停止、下使能、退出 App，再等待有限时长的仿真进程清理 IPC。禁止指向实机、在用总线或手工复用上次生成的配置。`--suite external` 跑标准 App，`--suite internal` 使用 `--app-build build/release` 的进程内 runner 做定位。`acceptance` 还包括两项 30 分钟测试，不能凭套件名字判断符合发布要求。

## 配置与运行契约

默认关闭。以下示例仅展示 streaming 节，`bind_address` 指定本机 UDP 地址。HTTP 监听由独立的 `http_host` 控制。不复制总线号、设备文件和路径。所有启动阈值均是仿真建议值。

```yaml
robot:
  master_type: mujoco
  streaming:
    enabled: true
    bind_address: 127.0.0.1
    command_port: 0
    first_command_timeout_ms: 1000
    command_timeout_ms: 250
    state_hz: 250
    max_readers: 4
    start_error: 0.035
    start_velocity: 0.03
    following_error: [0.08, 0.08, 0.08, 0.08, 0.08, 0.08, 0.08]
    velocity_scale: 1.0
    acceleration_scale: 1.0
    jerk_scale: 1.0
```

`command_port=0` 由内核分配端口。发布频率不能高于主站频率。跟随误差数组按驱动数配置，各项须不低于起始误差，缩放系数范围为 (0,1]。当前固定容量支持 1 至 7 轴，外部示例要求七轴。q 使用 rad，dq 使用 rad/s。速度、加速度、jerk 分别使用 rad/s、rad/s²、rad/s³。关节顺序以 start 返回的 joint_names 为准。起步检查最后一次成功位置指令、PDO 指令的一个计数容差、当前反馈、速度和安全状态。

### SDK 生命周期

1. 由隔离夹具先完成使能，确认 STOPPED、反馈新鲜且关节速度足够小。模型进程无自动使能逻辑。
2. `librocos::StreamingObserver({port, ""})` 独立订阅状态。`StreamingClient({port, ""}).start()` 获取控制权、建立会话并开续约线程。实际使用时须保存客户端对象，不能临时构造后立即析构。
3. 用 `tryReadLatest` 等待相同会话的有效初始快照，使用 `state.ref.q` 初始化目标。每次获取新目标时设置严格递增的非零 seq、同机 `rocos::stream::Now()` 单调纳秒时间 sampled、dof 和 q。可通过 `has_dq=true` 提交整组 dq。省略时速度全部归零，不继承上一帧。
4. 调用 `sendJointTarget` 后继续读反馈。套接字发送成功不代表执行成功，按 instance、session、applied 关联。`tryReadLatest` 可能返回 Updated、Unchanged、Stale、Closed、ProtocolError。未收到任何状态时序号为零。模型示例在状态年龄达到 100 ms 或会话异常时停止发送。观察器回调线程仅写有界队列，CSV 由独立线程落盘。
5. `stop()` 优先请求制动，不等待心跳线程或发送日志刷盘。`waitStopped(timeout)` 确认会话关闭和 STOPPED。析构会尝试停止和释放租约。要求再次控制时新建对象、重新授权并读取新反馈。App 重启后必须销毁旧订阅，再订阅新实例。读者不会自动重启写会话。

外部工程仅需 `find_package(librocos CONFIG REQUIRED)` 并链接 `librocos::librocos`。示例源文件见 [model.cpp](../examples/streaming/model.cpp)、[observer.cpp](../examples/streaming/observer.cpp)。下列命令用于已由你隔离、验证和使能的专用仿真实例，分别在两个工作目录运行以保留日志。PORT 是该 App 的 HTTP 端口。

```bash
"$P/bin/librocos_streaming_observer" "$PORT" single 70
"$P/bin/librocos_streaming_model" "$PORT" single 61 mixed 42
```

模型模式为 q、dq 或 mixed，最后一个参数为种子。发送曲线来自示例，不代表训练模型的输出质量。观察器只读。订阅前需要给回环 UDP 端口完成确认。有效快照随 Streaming 会话产生，结束后仅短时发布终态，常规 IDLE 查询用机器人状态接口。

### 本地 HTTP 草案

单臂前缀 `/api`。JSON 响应先检查 success、code、message，再取 data。写操作携带 `X-Rocos-Client-Id` 与 `X-Rocos-Control-Token`，沿用 `POST /control/acquire`、`/control/heartbeat`、`/control/release`。示例每约 250 ms 续租，夹具使用 3 s 控制租约。只读 GET 和 UDP 命令均不能延长控制租约。令牌与 UDP 写密钥只用于对应本机实例，禁止写入报告。

| 相对路径 | 主要参数与结果 |
|---|---|
| POST /robot/streaming/start | 本机 UDP 源 port，可选 request_id。返回 version、instance、session、key、port、paired、limits。相同活动请求与端点可重试。冲突、过期请求拒绝 |
| POST /robot/streaming/stop | session。响应仅确认已请求停止，调用方须继续查终态 |
| POST /robot/streaming/subscribe | 只读者的本机 port。返回 instance、reader、port、hz、arm、master_id。2 s 内 UDP 确认，之后每 500 ms 续订，独立于控制租约 |
| GET /robot/streaming/status | source、state、active、valid、实例与会话、读者数、周期、年龄、各阶段序号、反馈、目标、参考、提交、错误及计数器，无写密钥 |

### UDP v1 草案

单个数据报最大 1200 字节。整数和 IEEE 754 binary64 按大端传输，不传 C++ 结构内存。所有下表的 64 位标识必须无损处理，使用 JavaScript 时不要经由普通 Number 截断。精确编码见 [wire.hpp](../src/streaming/wire.hpp)。

| 区段 | 顺序 |
|---|---|
| 24 字节头 | 魔数 RCS4，u8 版本 1，u8 类型，u16 总字节数，u64 instance，u64 session 或订阅读者 ID |
| 类型 1 单目标、2 双目标 | 两个 u64 写密钥字，u64 seq，i64 sampled，随后一或两个目标块 |
| 目标块 | u8 dof，u8 has_dq，dof 个 q，存在速度时再跟 dof 个 dq |
| 类型 3 确认、5 退订 | 无负载，来自已登记的读者源端口 |
| 类型 4 状态 | 依次为 64 位 reader、状态序号、cycle、received、planned、applied、source_us、stamp、submitted、rejected、covered、replans、plan_ns、目标 sampled。随后 u8 phase、u8 reason、i32 error、u8 有效位，目标块，依次为 actual、velocity、torque、参考 q/v/a、cmd 各 dof 个浮点数 |

有效位低两位依次表示反馈与输出有效。stamp、submitted 和目标 sampled 使用同一主机单调纳秒，source_us 属于主站时基，只比较同源时间差。received、planned、applied 是序号，不能当作数量。拒收无效包不刷新超时。最新目标覆盖、规划采样、硬件提交分别记录。设置 `ROCOS_STREAM_TRACE_DIR` 时每臂额外记录同一格式的全速状态流，reader 为 0，状态序号等于 cycle。环形队列最多 2048 条，溢出计入 trace_drops。未设置时不启用该证据通道。

## 规划与保护

新目标从已提交的 q、v、a 重规划。正常段仅使用 Ruckig 离散时长位置规划，每周期还检查从候选点能否安全制动。限值取模型和驱动交集，加速度取加速和减速中较小值，速度留浮点裕量。制动分段检查三次位置曲线的 Bernstein 包络、二次速度的端点和内极值、加速度和 jerk。只读核对离散 V/A/J、位置耦合及提交回读，不再经过原 RCI 的低通和逐级整形。重复主站时间戳重新保持前一个已提交点，不推进轨迹或制造虚假的零速样本。只有执行器确认提交才推进参考和 applied。

phase 从 0 至 6 分别为 Waiting、Tracking、Holding、EndBrake、StopBrake、Finished、Fault。非零末速度是经过目标时的速度。目标不再更新时进入 EndBrake，再保持在制动终点。目标不变的续发只更新有效期及序号。新目标可以从制动过程的已提交状态接续。命令到期以 sampled 为起点，停止锁存后不会因迟到包而恢复。

reason 从 0 至 8 分别为无、主动停止、首包超时、目标过期、租约失效、对侧停机、不可行、反馈异常、输出异常。正常停止回到 STOPPED，下使能经停止后进入 IDLE。总线或反馈故障还要检查 Robot 的 ERROR_STATE 与日志，最后一个有效快照可能仍保留此前的 reason。不得用旧快照推断已经停稳。
