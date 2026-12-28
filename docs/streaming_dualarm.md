# StreamingServo 双臂调用

**独立 dualarm 分支，本次匹配 v4 控制库 4.0.0-rc.2。** 版本号指控制库，双臂应用保留自己的版本。本地接口草案未发布至 Apifox。另见[双臂验证记录](streaming_dualarm_test_report.md)与[既有双臂功能](../dualarm/README.md)。

## 独立构建和升级

先按 v4 分支的 `docs/streaming_servo.md` 安装控制库和客户端 SDK。下列命令在 dualarm 分支根目录执行。本次 `V4_PREFIX` 指向更新了主站检查的本地安装包 `../rocos-app-v4/build/v4/prefix`。旧的 `sync-v4/prefix` 仍限仿真。`DUAL_MODEL_ROOT` 指向完整双臂 MuJoCo 模型目录，包含 app、urdf、mjcf 与硬件配置。

```bash
export V4_PREFIX="$(realpath ../rocos-app-v4/build/v4/prefix)"
export P="$PWD/build/dualarm-v4"
cmake -S . -B build/standalone -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$V4_PREFIX" -DROCOS_DUALARM_MODEL_DIR="$DUAL_MODEL_ROOT/urdf"
cmake --build build/standalone --parallel 2
ctest --test-dir build/standalone --output-on-failure
cmake --install build/standalone --prefix "$P"
python3 dualarm/tests/check_controller_dependency.py "$P/bin/rocosDualArmMain" "$V4_PREFIX/lib/librobot.so.4"
"$P/bin/rocosDualArmMain" --config="$P/share/rocos/dualarm/config/app.yaml" --check_config
cmake -S examples/streaming -B build/standalone-sdk -G Ninja -DCMAKE_PREFIX_PATH="$P;$V4_PREFIX"
cmake --build build/standalone-sdk --parallel 2
```

根 CMake 使用 `find_package(rocos_robot 4 CONFIG REQUIRED)`，SDK 必须来自同一前缀。找不到包时配置失败，不回退到该分支历史单臂源码。安装时保留到控制库的运行时搜索路径，未复制控制库。模型目录包含 shoulder 模型时一并安装两套模型和配置。未配置模型时仍可安装程序、双臂 SDK 和 CMake 包。

升级单臂库时先在新目录安装 v4，切换到全新的双臂构建目录并指定新前缀。重新编译、安装并复测两套配置后再切换应用。保留旧应用及对应控制库前缀可回退。`Robot` 的 C++ 对象布局仍可能变化，禁止直接覆盖旧版动态库。

## 一套 App 管理两臂

`rocosDualArmMain` 在同一进程内创建两个来自 `rocos::robot` 的独立实例。无需另外启动单臂进程。一个 MuJoCo 世界包含两条七轴链，一个 App 内有两个 Robot，分别有主站、控制权、运动状态、关节限值、Streaming 通道和日志上下文。HTTP、诊断和场景模型由顶层统一提供。两臂均须使用独立的设备文件、工具目录和非重复的主站 ID，周期一致。在同一 URDF 中区分 base、tip 和关节绑定。使用 legacy 或 shoulder-v1 时，仿真场景、硬件、App 配置、URDF 必须属于同一配置组合。

单臂配置中的 `robot.streaming` 分别控制左右两侧是否开放。群组写入要求两侧均已启用 Streaming，工作在 position/CSP，并由调用方显式使能至 STOPPED。`GET /api/arms` 用于发现能力。任一侧未准备好时先解决该侧问题，不自动改变另一侧的工作模式。

### 区分实机与仿真

本地草案新增布尔字段 `data.capabilities.streaming.hardware`。仅在两臂均由非仿真主站提供反馈且两个 Streaming 通道均已建立时返回 true。仿真或缺少任一通道时返回 false。两个 Streaming 通道分别连接仿真与实机时，配置加载直接拒绝。沿用 v4 的 Hardware、CSP、控制权和超时保护，未增加硬件专用的规划路径。

`--check_config` 输出的 `streaming.hardware=true` 只描述配置。进程运行后的 `GET /api/arms` 表明通道能力。两者都不表示从站已处于 OP、驱动已使能或机械臂可以运动。对实机双臂使用各自的设备文件和主站映射。顶层 `http_host` 控制 HTTP 监听，默认 `127.0.0.1`。启用 Streaming 时也可指定本地网卡地址或 `0.0.0.0`。只绑定单个网卡地址时，本机使用回环地址的 SDK 和 DDS 节点将无法接入。跨机部署应限制 HTTP 端口的来源，控制接口与状态读取共用此端口。Streaming UDP 仍使用回环地址，诊断服务按 `diagnostics.host` 单独配置。本次未能在线核对 Apifox，未发布接口契约。

安装目录中的 `app.yaml` 和 `app_shoulder.yaml` 保持默认关闭。随模型安装的 `app_streaming.yaml` 与 `app_shoulder_streaming.yaml` 显式启用本机 MuJoCo Streaming，引用 `streaming_sim.yaml`。这两份配置只用于匹配的仿真环境。自动测试会用私有端口和临时主站单独配置，不启动已有的主站 0/1。

## SDK 选项

| 模型程序 ARM 参数 | SDK 写入端 | 状态订阅 |
|---|---|---|
| left | `librocos::dualarm::Client({port, "left"})` | left |
| right | `librocos::dualarm::Client({port, "right"})` | right |
| both | 两个客户端，分别调用 sendJointTarget | left 与 right |
| pair | `librocos::dualarm::Client({port, "pair"})`，调用 sendPair | left 与 right |

在外部 CMake 工程中将双臂和 v4 的安装前缀都加入 `CMAKE_PREFIX_PATH`。链接导出的目标即可获得双臂静态库、头文件和 v4 客户端依赖。模型客户端不需要链接控制器或编译 App。

```cmake
find_package(rocos_dualarm CONFIG REQUIRED)
target_link_libraries(my_model PRIVATE rocos::dualarm)
```

`both` 只用于示例的独立双写模式。RCI 仍按 `librocos::Options::arm` 选侧，使用原协议。以下 C++17 片段假设隔离仿真已经完成两侧使能，`port` 为双臂 App 的 HTTP 端口。完整的 20～100 Hz 变频循环和独立读者见[模型示例](../examples/streaming/model.cpp)及[观察者](../examples/streaming/observer.cpp)。

```cpp
#include <dualarm_streaming.h>
#include <thread>

bool sendOnePair(int port) {
    using namespace std::chrono_literals;
    using namespace librocos;
    StreamingObserver left_reader({port, "left"}), right_reader({port, "right"});
    dualarm::Client writer({port, "pair"});
    const auto session = writer.start();
    dualarm::PairObservation sample;
    const auto deadline = std::chrono::steady_clock::now() + 800ms;
    while (!dualarm::readPair(left_reader, right_reader, session, sample)) {
        if (std::chrono::steady_clock::now() >= deadline) {
            writer.stop();
            writer.waitStopped(3s);
            return false;
        }
        std::this_thread::sleep_for(1ms);
    }
    JointTarget left{}, right{};
    left.dof = right.dof = 7;
    left.seq = right.seq = 1;
    left.sampled = right.sampled = rocos::stream::Now();
    left.q = sample.left.state.ref.q;
    right.q = sample.right.state.ref.q;
    left.q[5] += 0.005;
    right.q[5] -= 0.005;
    right.has_dq = true;
    right.dq[5] = -0.01;
    writer.sendPair(left, right);
    return writer.finishPair(left_reader, right_reader).normal_stop_confirmed;
}
```

同一写会话使用严格递增的正序号和共同的单调时钟时间戳。`readPair` 校验两份快照的实例、会话、周期、有效位、阶段、故障及 100 ms 新鲜度。初次订阅要限时等待，可用 `sample.applied(session, seq)` 判断两端是否均已提交指定序号。两端独立采样，调用者仍需检查采样时间差。

正常结束调用 `finishPair`。默认最多等 50 ms 观察末帧，随后请求停止，并用默认 3 s 轮询预算核对双侧停止。HTTP 调用自身也耗时。`final_applied` 表示停前已观察到双方提交末帧，`stopped` 表示同一组均已结束且无错误，`normal_stop_confirmed` 同时要求末帧与发出的序号相符且停止原因为主动停止和同组联停。读者失效或超时仍请求停止，失败不可按成功处理。异常路径直接调用 `stop()` 和 `waitStopped()`，跳过末帧等待。通信失败可能抛出异常，上层应停止继续写入并独立核实状态。每次重启会话创建新客户端。

绝对目标向量各按其 start 返回的关节名排序。不要把示例中的增量反复累加到实时反馈。当前示例以固定起点生成正弦，两个第六关节幅度和方向不同。旧 RCI 的位置、阻抗等控制仍由各自原有配置决定。

## HTTP 双臂管理与数据

本地草案使用 `{success, code, message, data}` 响应。先检查 `success`。以下 GET 均不需要写权限。HTTP 用于发现、状态和会话管理，实时成对目标经 SDK 的 UDP 数据通道下发。

| 方法和路径 | 请求和返回 |
|---|---|
| `GET /api/arms` | 查看 `controller_version`、`pair_api_prefix`、`capabilities.pair_state` 和 `capabilities.streaming.paired` |
| `GET /api/arms/pair/robot/info` | 同一 App 的 `instance_id` 和左右 `joint_infos`、控制器信息，Streaming 关闭时仍可用 |
| `GET /api/arms/pair/robot/state` | `instance_id`、`left`、`right`，各侧与分侧状态格式一致，按顺序取样 |
| `POST /api/arms/pair/robot/streaming/start` | `{"port":43001,"request_id":"demo-1"}`，端口须为写者已绑定的 UDP 源端口，使用两份租约 |
| `GET /api/arms/pair/robot/streaming/status` | 查询组会话、提交进度、终态及两侧的详细快照 |
| `POST /api/arms/pair/robot/streaming/stop` | `{"session":123}`，替换为 start 返回的正整数，需相同的两份租约。返回请求后的即时快照，继续轮询 status 确认 |

使用可精确解析 64 位无符号整数的 JSON 客户端处理 session 和 instance。正常结束时，先核对 `same_group`、`session` 和 `complete_seq == pair_seq == 本地末序号`，再提交 stop 并轮询至 `normal_stop_confirmed`。若等待超时或状态失效，应立即请求停止并记录失败。`pair_seq` 是服务端最新发布的序号，`complete_seq` 取两臂已提交序号的较小值。`last_pair_applied` 只确认服务端发布的非零末序号。丢包或拒收可能让它停留在上一帧，必须比对本地序号。`stopped` 单独成立时可能是超时停机。已提交指参考输出成功提交，不能推断真实关节到达目标。


- 分侧前缀为 `/api/arms/left`、`/api/arms/right`。每臂各自调用 `/control/acquire`、`/control/heartbeat`、`/control/release`。Streaming 的相对路径与单臂相同。只有订阅和读取状态可以免写授权。
- 成对写使用 `/api/arms/pair/robot/streaming/start` 和 `stop`。相同 client_id 先取得两份租约，分别经 `X-Rocos-Control-Token`、`X-Rocos-Right-Token` 提供，另带 `X-Rocos-Client-Id`。SDK 在获取第二侧失败时会释放已获得的租约。App 按左、右顺序处理，右侧启动失败则请求左侧退出，不能执行成对目标。
- 双臂 start 返回 limits 和 right_limits。成对 UDP 发往该响应的 port，使用该组的 instance、session 及写密钥。一帧一个 seq 和 sampled，先左后右两个完整目标块。各自独立决定 has_dq。任一侧值域错误、缺失、包长错误或来源不符会拒绝整对。
- 两个目标槽均写入后才发布同一个序号。等待双侧都成功提交本对目标才能接收下一对，过早的包会被拒绝。每侧分别从自己的已提交状态生成轨迹。若一侧提交后超过 5 ms 仍无另一侧提交，执行联停。已经提交的指令不能回滚。单侧关闭、过期或故障也会触发同组退出。独立模式没有这层联停。
- `GET /api/arms/pair/robot/streaming/status` 返回 left、right、same_group、sample_delta_ns。检查两侧 group_id、active、valid、applied 及采样时间，再解释 pair_seq 和 complete_seq。left_ns、right_ns 在切换过程中可能还对应不同序号，应以同一序号各自的首次成功提交时间计算偏差。没有 pair 订阅，始终逐侧读取并检查各自的 instance 和 session。
- 控制权、命令 TTL、状态订阅期限相互独立。模型示例在任一必需读者失效时停止写入并回收其持有的会话。应用如果希望独立模式下单侧网络异常时另一侧仍能运行，需要两套独立的策略和异常处理。单侧命令过期不会在 App 内停止独立健康侧。

**成对提交不保证机械同步。** 两套 Ruckig 分别求解，本版没有共同到达时间、双臂避碰或闭链约束。不要用于相对位姿必须恒定的协作搬运。未连接实机或灵巧手。

## 自动启动同一场景中的四进程

使用包含 dualarm 模型的 MuJoCo 工程。P 指向上面的双臂安装目录。在线服务默认未启用 Streaming，测试脚本在新的目录里生成本次实例私有配置。

```bash
export DSIM="$DUAL_SIM/build/headless/bin/rocos_mujoco_sim"
python3 scripts/test_streaming_dualarm_mujoco.py --app-prefix "$P" \
  --sim-bin "$DSIM" --model-root "$P/share/rocos/dualarm/model" \
  --profiles legacy,shoulder-v1 --suite smoke --output build/check-dual
```

把 smoke 改为 external 并指定新目录可执行按侧、保持、同时异频、整对写入与故障测试。acceptance 另外包含 30 分钟的独立到成对模式切换。另可从源码运行单例。保留所有权和总线检查，不允许使用默认主站。

```bash
python3 test/streaming_mujoco.py --sim-bin "$DSIM" --model-root "$P/share/rocos/dualarm/model" \
  --bin "$P/bin" --clients "$P/bin" --arm pair --mode mixed --seconds 61 \
  --seed 42 --shoulder --output build/check-pair
python3 test/streaming_metrics.py build/check-pair
"$V4_PREFIX/bin/streaming_replay" build/check-pair/cycles-1.bin 10000 1
"$V4_PREFIX/bin/streaming_replay" build/check-pair/cycles-2.bin 10000 1
```

上面的 10000 仅适用于本次双臂仿真的 jerk 配置。不能套用到 Talon 单臂或其他硬件。人工接入已隔离实例时，两个独立终端各执行一条命令，先观察后启动模型。测试脚本已经自动完成这两步，运行脚本期间不要再开第二个写者。

```bash
"$P/bin/librocos_streaming_observer" "$PORT" pair 70
"$P/bin/librocos_streaming_model" "$PORT" pair 61 mixed 42
```
