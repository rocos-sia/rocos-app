# ROCOS-App 配置

实现依据：[已评审的配置文件规范](https://rocos-sia.feishu.cn/wiki/N1QKwpKtEicos3kpt55csqSrnrg)。本目录包含运行配置、Talon 模型资源和工具包；测试专用夹具仍位于 `test/`。驱动器单位变换和 HTTP 四字段迁移见下文。

## 目录与入口

```text
config/
  app.yaml                           # 软件参数、机器人/设备/用户配置选择器
  user.yaml                          # 唯一用户差量，初始为空映射 {}
  robots/talon/
    robot.yaml                       # 型号、版本、模型链、硬件和主站选择
    hardware.yaml                    # 驱动器/PDO/换算/限位及 joint_name 绑定
    ecm.yaml                         # master 下的 18 个 ECM 参数
    eni7.xml                         # ENI 原件
    robot.urdf
    meshes/
  devices/talon_001/
    device.yaml                      # 设备身份、工具安装、辨识结果引用
    identification/                  # 仅放本设备实际产生的辨识结果
  tools/demo_gripper/
    tool.yaml
    gripper.urdf
    meshes/
  scripts/                           # 源码示例脚本目录
```

默认示例为 **Talon、ECM、无安装工具**。原有驱动器参数、主站运行参数、URDF、mesh、ENI 保留；不为示例虚构辨识结果。原 `payload.yaml` 的零附加载荷用无工具状态表达，原 `joint_binding.yaml` 的映射已由硬件 `joint_name` 完整承接。`demo_gripper` 是可选用的示例工具包，默认不安装。

主程序不再内嵌源码目录路径。未传 `--config` 时只读取 `/opt/rocos/config/app.yaml`；源码运行必须显式指定入口，没有自动目录搜索或回退。

Talon 七个活动关节使用 URDF `revolute` 类型，模型位置、速度、力矩限制以标准 `<joint><limit lower="…" upper="…" velocity="…" effort="…"/>` 为准；URDF 中已移除 `<hardware>` 扩展块，驱动器、PDO、换算参数及 acc/jerk 等硬件配置统一放在 `robots/talon/hardware.yaml`，由硬件层读取。详见[后端迁移说明](../docs/design/pinocchio_backend_migration.md)。

URDF 的 `<mimic joint="source" multiplier="-1" offset="0.1"/>` 按 `q = multiplier * q_source + offset` 联动。是否有主动驱动只由硬件配置中的 `joint_name` 决定：有映射的 mimic 保留关节状态和指令槽位，但位置指令会被源关节计算值覆盖，不能单独写入；无映射的 mimic 不占驱动槽位、不要求绑定，前端利用原始 URDF 更新显示。主运动链中的无驱动 mimic 仍参与 FK/IK 和动力学，不会被当作固定关节忽略。支持多级引用，循环引用、缺失源关节和不可满足的联动限位会拒绝加载。驱动源必须有硬件映射；新增有驱动 mimic 不需要另设 YAML 联动参数。

```bash
cmake --build --preset release --parallel 2
# 不连接硬件、不启动 HTTP；检查配置、模型和绑定
./build/release/bin/rocosAppMain --config=config/app.yaml --check_config
# 校验并导出后退出，不启动主站或控制器
./build/release/bin/rocosAppMain --config=config/app.yaml --export_config=/tmp/talon-config
# 准备好主站或仿真器及快照目录权限后运行
./build/release/bin/rocosAppMain --config=config/app.yaml
```

`--config` 本身相对启动工作目录；此后所有路径相对**声明该路径的 YAML 文件**。例如 `app.yaml` 的 `robot_config` 相对 `app.yaml`，`robot.yaml` 的 `hardware_config` 相对 `robot.yaml`；`user.yaml` 中替换的路径相对 `user.yaml`。绝对路径也可用。工具资源仍遵守现有工具包完整性约束：模型、mesh 必须在包内，不能用绝对资源路径或 `..` 绕过包校验。

## 驱动器单位变换

`hardware.yaml` 中每个 `type: driver` 的 `transform` 使用独立的码值比例：

| 字段 | 含义 | 省略时 |
| --- | --- | --- |
| `pos_per_unit` | 位置码值/单位（rad 或 m） | `1.0` |
| `vel_per_unit` | 速度码值/(单位/s) | 当前 `pos_per_unit` |
| `torque_per_unit` | 驱动器力矩码值/单位力矩（N·m 或 N） | `1.0` |
| `load_torque_per_unit` | 负载力矩码值/单位力矩（N·m 或 N） | `1.0` |

读回公式为：位置 `(raw - offset_pos_cnt) / pos_per_unit / ratio`；速度
`raw / vel_per_unit / ratio`；驱动器力矩 `raw / torque_per_unit`；负载力矩
`raw / load_torque_per_unit`。位置、速度、驱动器力矩下发采用相应逆变换，位置继续按现有逻辑取整和校验限位。
`ratio` 只参与位置和速度变换，`offset_pos_cnt` 只作用于位置。
`torque_source: load_torque`（int16）使用 `load_torque_per_unit`。
`secondary_position`（int32）有传感器标定时使用下方电压换算，省略标定时使用 `load_torque_per_unit`。

关节力矩传感器可在驱动器的 `transform` 下添加可选标定，应用于映射到
`inputs.secondary_position_value` 的电压 PDO：

```yaml
transform:
  sensor_torque:
    offset_mv: 2496.0
    nm_per_mv: -0.0480186
```

传感器力矩为 `(pdo_mv - offset_mv) * nm_per_mv`。证书灵敏度单位为 N·m/V 时，
除以 1000 得到 `nm_per_mv`。两个字段须为有限数，`nm_per_mv` 须非零，可带负号。
旧字段 `mv_per_nm` 会被拒绝。缺少标定或 PDO 时，`GetJointSensorTorque()` 返回空值。
比例必须有限且非零，允许负比例表示方向反转。直接构造 C++ `Drive` 时各比例初值为 `1.0`，应显式设置所需比例；速度继承位置比例由 YAML 解析完成。

CSP 指令位置微分速度前馈默认关闭，可逐轴启用：

```yaml
velocity_feedforward: true
outputs:
  target_position: Target Position
  target_velocity: Target Velocity
  velocity_offset: Velocity Offset
```

开启时需要 ENI 中已映射 `0x60B1:00`（DINT）。`SetPosition` 使用连续主站周期的最终
浮点位置指令差分，按主站标称周期计算速度，写入 `round(dq * vel_per_unit * ratio)`。
首次、断周期、模式切换和停止时清零并重建微分基准。同一周期重复位置指令不推进前一周期基线。
关闭时，已映射的 0x60B1 持续发零。未映射时兼容旧设备。

旧 YAML 字段 `cnt_per_unit` 已更名为 `pos_per_unit`，使用旧字段会拒绝加载。
迁移时需按传感器实际单位设置负载力矩比例；它不再复用驱动器力矩比例或位置零点/传动比。
HTTP `joint_infos` 同步返回 `pos_per_unit`、`vel_per_unit`、`torque_per_unit`、
`load_torque_per_unit` 四个实际生效值，不再返回 `cnt_per_unit`。该破坏性变更将
`info_schema_version` 升为 `2`，能力标识为 `robot_info_v2`；旧客户端需要更新字段读取。
在线 Apifox ROCOS API 已同步四字段定义及含义；本地 OpenAPI 文件仅为该接口的同步快照。

## 覆盖及校验

加载顺序：内置默认值 → 选中的基础文件 → 一份 `user.yaml` → 已有显式 HTTP 命令行参数。选择器先应用，再读取被选文件，不读取已被替换的旧文件。不自动加载同目录其他 YAML，也不将 `effective.yaml` 当作输入。

`user.yaml` 只允许四个命名空间：

- `software`：软件参数，以及 `robot_config`、`device_config` 选择器。
- `robot`：模型路径/链、硬件与主站选择器、完整 `hardware` 列表及 `master` 参数。
- `tool`：名义 `tcp` 位姿。
- `device`：工具选择、`tool_install`、辨识文件选择，以及已有 YAML 辨识结果参数的差量。

对象递归合并，标量替换，数组整体替换。`0`、`false` 和允许的空串均生效。`null` 只用于明确允许为空的字段，不能用于删除任意参数；恢复继承请删除用户键。拒绝重复 YAML 键、未知字段、非法枚举/类型、设备与型号不匹配、重复硬件绑定和不完整模型关节覆盖。型号名称/版本、设备身份、辨识 `context` 不可由用户差量改写。

```yaml
# config/user.yaml：只改变 HTTP 和现场 CPU/网卡参数
software:
  http_port: 8081
robot:
  master:
    cpuidx: 2
    instance: 1
```

替换硬件列表时必须提供完整列表；仅修改某个驱动器也不能依靠数组下标深合并。较大的现场硬件/PDO 差异可以用 `robot.hardware_config` 或 `robot.master_config` 选择另一份完整文件。

设备零点结果通过 `calibration_files.joint_zero` 引用，格式如下。`joints` 被适配到 `device.calibration.joint_zero`；实测零点替代型号名义 `offset_pos_cnt`，用户差量再替代实测值，不做累加。

```yaml
schema_version: 1
context:
  device_id: talon_001
  robot: {name: talon, package_version: 1.0.0}
joints:
  joint_1: {offset_pos_cnt: 1234}
```

安装示例工具可在 `user.yaml` 写：

```yaml
device:
  tool_config: tools/demo_gripper/tool.yaml
  tool_install:
    parent_link: link_7
    position: [0, 0, 0]
    orientation: [0, 0, 0, 1]  # xyzw
```

当前机器人消费者仅支持在 `robot.tip_link` 安装，其他 `parent_link` 会报错。最终工具变换为 `tool_install × 局部 TCP`，只组合一次。`tool_tcp.yaml` 的实测局部 TCP 优先于名义 `tool.tcp`。TCP/负载结果必须携带匹配的设备、型号、工具名称/版本及安装上下文；旧的只有 `mass/com` 的文件不能直接作为新版辨识结果。

无工具时 `tool_config`、`tool_install`、`calibration_files.payload/tool_tcp` 必须为 `null`。有工具但未提供负载辨识结果时保持“未知负载”，不会将其当成已辨识的零负载。运动学/动力学 NPZ 目前没有可接入的消费者，非空引用会明确报错；不读取其数组并假装生效。

## 主站和快照

App 组合并校验配置；**独立主站负责实际消费主站参数**。本次不修改相邻 `rocos-ecm`、`rocos-igh` 仓库，也不增加主站启动器或配置热重载。

- ECM：源文件只允许根级 `master`。导出 `ecm.yaml` 保持新结构；`ecm-legacy.yaml` 仅用于旧 ECM 解析器，把具名枚举转为原数字并展开顶层。路径已绝对化，`auxclk/flash` 使用后端内部默认值。
- IgH：支持规范版本 `version: 2` 的结构读取、覆盖、校验和导出，根级 `slaves` 在组合时进入 `robot.master.slaves`。不将旧版 `version: 1` 或新参数静默降级。当前独立 IgH 程序尚需实现新版参数与运行状态控制，不能直接把导出文件交给旧版程序。
- MuJoCo：`master_type: mujoco` 的主站文件只包含 `master: {id: 0, cycle: 1000, state: op}`，描述已运行仿真器的共享内存连接，不需要 ENI 或 EtherCAT 从站配置。`cycle` 单位为微秒，须与仿真器 `cycle_time_us` 相同。App 不启动仿真器；导出的 `mujoco.yaml` 是 App 连接参数，不能作为 rocos-mujoco 的启动配置。[RCM 入口示例](app_rcm.yaml) 引用的 `robots/rcm/`、`devices/rcm_sim/` 不随本仓库提供。使用前需从 [rocos-resources](https://github.com/rocos-sia/rocos-resources) 核实并准备匹配的资源和设备档案。仓库内的 [Talon 仿真模板](robots/talon/mjcf/README.md) 仅适用于 Talon。
- 运行主站必须使用同一份导出参数，不能再通过未记录的主站 CLI 覆盖周期/ID。App 校验 `robot.ecat_id == robot.master.id`，连接后核对共享内存周期；PDO 名称、类型/位宽及实际拓扑仍须与主站配置和设备一致。`--check_config` 不进行总线发现或设备读回。
- `master.state` 接受 `init/preop/safeop/op`；App 控制进程仅允许 `op`。运行中改配置切换主站状态需要独立主站和运动互锁协同实现，本次不会触发状态切换。

### 共享内存 v2

App 仅连接 ABI 2：`/ecm_v2_{id}`、`/pd_input_v2_{id}`、`/pd_output_v2_{id}`、
`/sync_v2_{id}_{slot}`。ID 仍取 `robot.ecat_id`，无需在 `app.yaml` 配置内存文件名或布局版本。
公共库验证 magic、精确 ABI、结构尺寸、ready、PDO 长度及描述符边界后才开放访问；
连接失败会抛出可报告的异常，不创建空对象，也不扫描或兼容旧 Boost/v1 布局。

容量固定为 50 个从站、每从站每方向 25 个 PDO。IgH 的 `bit_length` 必须为 8 的倍数，
不支持位级 PDO；多字节 PDO 不要求自然对齐，App 缓存索引后通过公共库的 memcpy 值接口读写。
动态总线字段使用公共库原子访问方法；周期信号仅用于通知，不保证整帧 PDO 同周期一致性。

ECM 的 `master.command_timeout_ms` 默认 1000，允许 1–60000 ms，随主站配置导出，
由主站限制非实时邮箱请求的绝对截止时间。此参数不改变控制周期，也不改变客户端本地等待时间。
同一总线的 App 线程共用 `EcatConfig::getInstance(id)` 返回的对象及邮箱 mutex。
SDO 和统计复位只能在非实时线程调用；`resetCycleTime()` 已由公共库改为提交 `CMD_RESET_STATS`。
本地超时后必须用 `pollCommand()` 消费最终结果，或停机重连，不能清空邮箱或自动重试写入。
这些是 C++ 共享内存能力，本次未新增 HTTP 路由。

部署必须先停止主站、App 和监控进程，使用相同固定公共库版本重编译，再先启动主站、后启动 App。
每个总线只允许一个可写 App，由启动管理器保证；其他监控工具使用 `connect(true)`，
不得消费周期信号或写邮箱。无法保证单实例时不得启用。任一端异常退出后先停止另一端并关闭旧映射，
再重启两端，不支持热接管。仍使用旧共享内存的模拟器也必须迁移至 v2 才能连接。
实际设备身份、SDO 状态限制、故障超时和周期抖动仍需分别完成 ECM/IgH 实机验收。

普通启动在硬件初始化前写 `~/.local/state/rocos/config_snapshots/<device_id>/effective.yaml`；写失败则不初始化机器人。它是完成校验的**启动配置快照**，包含默认值、用户覆盖、最终显式 HTTP 参数、选中来源列表、用户覆盖字段和辨识上下文。它不代表硬件启动成功或设备读回结果，`snapshot.master_parameters_applied: false` 明确表示 App 未向独立主站下发参数。运行期 API 改动不会自动改写这份启动快照。

URDF、mesh、NPZ、ENI 在合并层保持不透明，只保留引用，不展开或嵌入快照。快照为原子替换、文件权限 `0444`，授权字段脱敏；主站派生配置含运行所需授权，权限 `0600`。导出拒绝覆盖本次读取的源配置文件。

新启动流程从 `device.yaml` 初始化工具，不叠加旧 `frames.yaml`。现有帧/工具导入导出接口仍保留其文件语义，默认帧输出位于设备目录的 `frames.yaml`；显式导入仍可使用。该输出不会成为下一次启动的隐含覆盖层；需要随启动持久采用的安装/TCP 参数应写入设备配置及其辨识引用。负载保存到已有新版结果文件时保留上下文；存在用户负载差量时拒绝默认回写，避免将人工修正伪装成原始测量。未引用的负载导出不会自动修改 `device.yaml` 的引用。

## 部署权限与升级

仓库不会自动 `chmod/chown` 开发目录。部署时按以下边界授权，目录本身也须限制写权限：

| 路径 | 普通用户权限 | 维护者 |
| --- | --- | --- |
| `config/app.yaml` | 只读 | 部署管理员；升级保留 |
| `config/robots/`、`config/tools/` | 只读 | 发行包维护者 |
| `config/user.yaml` | 授权维护用户可写 | 现场维护；升级保留 |
| `config/devices/` 与现场资源 | 按设备授权写入 | 现场维护；升级保留 |
| `~/.local/state/rocos/config_snapshots/<id>/` | 服务账户可原子替换输出 | 服务账户 |

快照目录根据运行账户的 `HOME` 自动创建，无需预先创建 `/var/lib/rocos` 或使用 sudo。Talon 示例保存到 `$HOME/.local/state/rocos/config_snapshots/talon_001/effective.yaml`。服务运行时应提供有效且可写的用户主目录；`HOME` 缺失或不是绝对路径时明确报错。启动失败记录为 Error 级别日志；日志系统尚未初始化时，标准错误输出使用 `[ERROR]` 标识。

`robots/tools` 目录建议管理员所有、目录 `0755`/文件 `0644`；含授权的主站源文件可用 `0640` 并给服务账户读取组。`app.yaml` 管理员所有；`user.yaml` 用维护组 `0660`，父目录保持管理员所有，防止普通用户替换只读入口。设备辨识目录由允许保存结果的账户维护。服务账户需读取全部所选资源，并写入日志、工具缓存、脚本及快照目录。生产部署可在入口中将日志、工具库、脚本路径分别设为 `/var/log/rocos`、`/var/lib/rocos/tools`、`/var/lib/rocos/scripts`。

升级不得直接覆盖整个 `config/`。保留已有 `app.yaml`、`user.yaml`、`devices/` 和现场自定义文件，仅更新归属明确的发行型号/工具包。本仓库现有 CMake 未启用完整安装器，本次不改变该打包边界。

## 代码入口

- `src/app_config.cpp`：文件选择、来源路径、合并、校验、结果适配及快照/主站导出。
- `src/rocosAppMain.cpp`：加载入口、显式 CLI 优先级、离线检查和启动快照。
- `src/hardware.cpp`：复用 `LoadConfigFromNode` 将合并结果转成已有 `HardwareConfig`；构造硬件时使用该结果。
- `src/robot.cpp`：使用硬件 `joint_name` 绑定模型链，应用零点换算后的硬件配置、负载与工具。
- `src/frame_registry.cpp`：将已选择的工具包及设备安装/TCP 初始化为运行时不可变快照。

旧单文件配置仍可通过显式 `--config=<旧文件>` 使用原解析路径，不能与新版覆盖混用；不支持由旧格式生成完整组合快照。仓库不再保留重复的旧默认配置。

### 关节阻抗模式（辨识模型）

正式 APP 的 `jnt_imp` 仅允许已使能、STOPPED、CSP 稳定保持的机械臂进入。
在机器人 manifest 或 user override 中可选配阻抗配置的路径：

```yaml
# robot.yaml
impedance_config: identification/identified_impedance.yaml
# 也可在 user.yaml 的 robot: 下声明同一字段；路径以声明文件为基准。
```

配置缺失、文件无效、URDF SHA-256 不一致、动力学/摩擦模型任一缺失、轴名或硬件映射不一致，
都拒绝阻抗模式；位置模式不受影响。复用 Studio 导出的阻抗配置格式（见
[辨识示例](../examples/dynamics_id/README.md)），正式控制器额外要求
`gravity_preload_error_limit`：每轴允许的实测 CSP 保持力矩与模型纯重力力矩差值（Nm），
必须为正、不能高于对应 `torque_limit`，须根据实际静态验证选择，不使用通用默认值。
两份辨识模型均需提供匹配的 URDF 指纹。温度项非零而硬件无实测温度接口时拒绝加载。

```yaml
# identified_impedance.yaml 中的附加部分（以下只演示两轴配置格式，非实机推荐值）
gravity_preload_error_limit: [0.5, 0.5]
friction_velocity_deadband:
  enabled: true
  joints:
    joint_1: {zero_below: 0.005, full_above: 0.015}
    joint_2: {zero_below: 0.008, full_above: 0.020}
```

开启死区时，所有关节均需配置阈值，单位 rad/s，满足 `0 <= zero_below < full_above`。
采用 smoothstep 平滑恢复摩擦补偿；实际速度仍直接用于阻尼和安全校验。
`kp`、`kd` 从辨识阻抗 YAML 读取，弹簧阻尼模式使用经过验证的正增益；显式配置零刚度可作拖动。
`friction_scale: 0` 允许关闭补偿但仍要求有效摩擦模型。
控制器 C++ 接口可调整刚度、阻尼、摩擦比例和死区；两份模型必须原子加载，不允许在 CST 运行中替换。
这不增加 HTTP 或 VIZ API。

CSP→CST 接管前检查实际位置、速度、驱动器实际力矩、模式反馈、状态字和数据新鲜度；
连续三个新周期均通过停稳和逐轴重力差值校验才预写纯模型重力力矩。
等待至少两个新的主站周期后再请求 CST，并验证每轴 6061=10、6041 Operation Enabled 及 bit12。
无需重复使能或固定等待 5 秒，保留当前姿态为弹簧平衡点。
正式控制周期继续检查实际反馈、目标位置、速度、力矩幅值、变化率以及驱动器模式和使能状态；
模型/配置与当前硬件/URDF 安全限值取严格约束。切换后或控制中出错请求安全停止。

在需要按阻尼比设计时，配置 `damping_ratio`（无量纲，每轴 0–2），
`kd` 作为实际阻尼系数的下限，保留零刚度状态的基础阻尼：
`Kd_i(q) = max(kd_i, 2 * damping_ratio_i * sqrt(M_ii(q) * kp_i))`。
默认 `damping_inertia_source: identified`，完整惯性矩阵需有限、对称、正定。
若辨识基参数无法构造正定惯量，可经明确配置使用 `urdf_reference` 作为独立阻尼设计参考，
动力学及摩擦补偿仍严格使用辨识模型；没有任何自动回退。
该参考阻尼比仅是逐轴设计指标，不证明耦合系统实机过阻尼。
缺少 `damping_ratio` 时保留原先固定 `kd` 控制行为。
`SetDampingRatio()` 用于阻尼比，`SetDamping()` 仍为物理阻尼系数/下限，
`GetDamping()` 返回最后实际计算的有量纲阻尼系数。

CST 周期发生 `ForceLimit (-2309)` 时，日志区分 `actual_feedback`、
`requested_before_rate`、`command_after_rate`，按 1 起始的关节编号和同一周期记录
实际/目标位置、实测速度、超限力矩/阈值、刚体力矩、摩擦、弹簧、阻尼、未限幅目标和上次下发值。
先请求安全停止再记录诊断，不改变原保护判据；若实测超限时同一快照无法计算某项，以 nan 标记，
不复用上一周期的补偿结果。

故障复位与每次 APP 重新使能统一走安全的下使能 CSP 保持准备：退出旧控制线程，
锁存安全停止、销毁旧控制器、确认所有驱动均为 Switch On Disabled，读取新鲜的实际编码器值，
预写 Target Position，清零已映射的 Target Torque、Target Velocity、Velocity Offset（及 Torque Offset），
再请求 CSP，并等待新鲜主站帧和 6061=8 确认。重建 PositionController 与 MoveHold，
Reset 只进入下使能 IDLE；再次使能前重复采样准备。只有实际驱动确认 CSP/使能后才启动控制循环。
缺少模式反馈的物理硬件拒绝使能；明确配置为 MuJoCo 的仿真主站可依据其输出模式和新鲜状态帧，
已有模式反馈时仍须验证。原阻抗控制器不会在 Reset 后自动恢复。

已使能的关节阻抗 → 位置模式切换仅在 STOPPED、实测速度满足停稳检查且驱动器确认 CST 时允许。
暂停控制循环的输出更新，保留现有 CST 力矩，将实际编码器位置预写入 Target Position，
并清零速度及速度前馈。至少等待两个新的主站周期后请求 CSP；确认所有驱动器 6061=8
且仍为 Operation Enabled 后才清零目标力矩及力矩前馈。使用同一个已验证的保持位置
初始化 PositionController 指令基线和 MoveHold，避免旧阻抗平衡点在首次 CSP 周期造成指令跳变。
若接管前位置不稳定则拒绝切换；若已请求模式切换后验证失败，则请求安全停止并进入错误状态。
不放宽原有位置、速度或力矩限制。

停稳检查在 Reset、重新使能和 CST→CSP 交接中采用同一判据：实际速度不超过
0.02 rad/s（且不超过硬件速度上限），相对于固定预置位置的编码器偏差不超过 4 counts，
同时不超过 0.0002 关节单位（旋转轴为 rad，移动轴为 m）。实测右臂静止编码器峰峰值 3 counts，
该容差仅覆盖量化波动；不会逐周期移动预置目标或放宽运行速度/位置/力矩限制。
超出容差、持续偏移、反馈失效或模式未确认仍拒绝交接，记录失败阶段及各轴状态。
