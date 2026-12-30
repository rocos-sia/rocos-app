# Dynamics ID：整机辨识与 Hardware 阻抗验证

这两个独立程序直接连接新版 EtherCAT v2 共享内存，不创建 Robot、Executor 或 HTTP 服务。
Hardware 内部仍负责 CiA 402 上下使能；程序显式调用 `WaitForSignal()` 同步周期。
这两个入口为 Hardware 构造函数传入周期等待超时；其他调用方默认仍保持无限等待行为。
运行时应由该独立程序独占所选驱动器的目标 PDO，不能同时运行另一个控制这些轴的 App。

## 文件与工作流程

本目录完成整机激励采集、辨识模型接入和阻抗验证，不涉及负载辨识。

| 文件 | 作用 |
| --- | --- |
| [dynamics_id_main.cc](dynamics_id_main.cc) | CSP 激励执行，记录实测 `q/dq/tau` |
| [excitation_trajectory.hpp](excitation_trajectory.hpp) | 读取并计算 Studio 的 Fourier 轨迹 |
| [friction_sweep_trajectory.hpp](friction_sweep_trajectory.hpp) | 读取并计算 Studio 的单关节摩擦往返协议 |
| [export_impedance_model.py](export_impedance_model.py) | 将 Studio 的 `Pβ` 导出为 C++ 可加载的 JSON |
| [identified_joint_impedance.cpp](identified_joint_impedance.cpp) | 辨识刚体模型、摩擦补偿与 PD 阻抗计算 |
| [joint_impedance_main.cc](joint_impedance_main.cc) | CSP 定姿启动、CST 模型验证与诊断记录 |
| [experiment_common.hpp](experiment_common.hpp) | 关节绑定、反馈检查、周期同步和退出处理 |

```text
Studio 生成轨迹 → Hardware 执行与采集 → 实测 CSV
→ Studio 辨识 → 导出 Pβ 和摩擦模型 → joint_impedance 计算 Nm
→ Hardware 转换并下发
```

以下构建和运行命令均从仓库根目录执行。

## 构建

先按 [主仓库构建说明](../../README.md#cmake-presets) 准备子模块和 Pinocchio 前缀。以下命令使用独立于预设的 `build/` 目录。

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH="$PWD/build/deps/prefix"
cmake --build build --target dynamicsIdMain jointImpedanceVelocityMain -j2
```

`identification_hardware` 复用 `src/hardware.cpp`；两个入口不链接 `librobot`。
`IdentifiedJointImpedanceController` 从旧 `gs_dyn` 分支的 `joint_impedance` 迁入，
与 App 自带的 `JointImpedanceController` 使用不同名称，保留辨识模型与摩擦补偿算法。

## 单位与映射

- 位置 rad，速度 rad/s，力矩按关节侧 Nm 接口约定。
- `SetPosition(q)` 内部转换码值并加零点；`GetJointVelocity()` 不减位置零点。
- CSV 的 `tau_i` 直接来自 `GetJointTorque()`，不再乘 `ratedTorque/1000`。
- 控制器输出 Nm，直接传给 `SetTorque()`，不在外部转电流。
- `torque_per_unit` 使用 Hardware YAML 中的现有值，程序不标定或覆盖它。
  真正的 Nm 量纲依赖该值正确，当前迁移不代表标定完成。
- 以关节名称匹配硬件 ID，使用 `SetJointBinding()` 绑定模型顺序。
  整机实验要求模型/轨迹覆盖配置中的所有驱动器，避免批量使能额外轴。

位置和速度使用不同的零点规则，当前速度修复为：

```text
位置读取：(position_raw - offset_pos_cnt) / pos_per_unit / ratio
速度读取：velocity_raw / vel_per_unit / ratio
位置下发：q_rad * pos_per_unit * ratio + offset_pos_cnt
```

`GetVelocity()` 批量调用 `GetJointVelocity()`，因此同样不减位置零点。
这里按已约定的驱动速度反馈为码值/秒使用。回归测试覆盖非零零点下的静止、正转和反转，
并检查位置读取仍扣除零点。

Hardware YAML 与模型 URDF 分离，不再读取 URDF 中旧版 `<hardware>` 标签。
实验程序验证必需 PDO 确实存在，避免 Hardware 对缺失反馈返回零而被当作实测。
当前 Hardware 未提供模式显示读取接口；程序写模式并等待周期后使能，
这不等于核实了驱动器的 `6061` 模式反馈。设备 PDO/模式配置仍须与 CSP/CST 对应。

## 激励采集

输入 Studio 导出的 `trajectory.json`。也接受 `trajectory.csv` 路径，实际读取同目录 JSON。
执行保存的 sin⁴ 包络 Fourier 函数，不重新优化轨迹，不使用参考导数代替实测速度。

```bash
# 只解析文件、检查轨迹和硬件配置，不连接共享内存。
./build/bin/dynamicsIdMain --check_only \
  --hardware=/absolute/path/hardware.yaml \
  --trajectory=/absolute/path/trajectory.json

# 已准备好的 EtherCAT 主站或兼容仿真主站；会切换 CSP 并使能。
./build/bin/dynamicsIdMain --id=0 \
  --hardware=/absolute/path/hardware.yaml \
  --trajectory=/absolute/path/trajectory.json \
  --loops=4 --time_scale=1 \
  --output=/absolute/path/measurements.csv
```

顺序为：确认下使能 → CSP → 预置当前位置 → 使能确认 → 五次平滑过渡到中心 →
稳定 → 激励和采集 → 结束保持 → 下使能 → 写盘。
`SetPosition()` 不等待周期，所以等待由主循环显式完成。
每次写入前（包括预置、过渡、激励和保持）都检查目标维度、有限值、硬件位置限位及
`abs(q_target - q_last_sent) / dt` 指令速度。`dt` 取 `Hardware::GetDt()` 读到的主站周期，
下发速度上限取硬件 YAML 的 `vel`，轨迹预检采用硬件与 Studio 轨迹速度上限的较小值。
第一条指令以实测位置为基线，之后仅在成功调用 `SetPosition()` 后更新基线。
过渡阶段允许从轨迹位置范围外、硬件限位内的姿态出发；激励阶段继续检查轨迹自身位置范围。
超限目标整组拒绝下发，不裁剪、不补点；程序请求下使能后保存已有采样及失败原因，
其中指令速度错误包含关节名、前后目标、周期、计算速度和上限。
每次收到主站周期通知，过渡推进 `dt`，激励轨迹推进 `dt * time_scale`。`time_scale`
范围 `(0,1]`，参考导数按其相应幂次缩放。
CSV 中的时间与反馈始终是实际值，导入 Studio 时不要再次应用该缩放。

主列：`time,loop,q_1,dq_1,tau_1,...`，顺序等于轨迹 `joint_names`。
速度来自驱动器反馈；Studio 再从实测速度估计加速度。
采集前预分配固定容量缓存，运行中不写 CSV；失败时下使能后保存已有样本。
旁路文件 `<output>.meta.yaml` 记录关节映射、原始换算参数、标称周期和完成/失败状态。
输出以排他方式创建，不覆盖已有实验。

`--tracking_error` 默认 0.2 rad，比较反馈与上一条位置命令。
`--max_cycle_gap` 默认 0.020 s。时间断流、状态异常、超限或 SIGINT/SIGTERM 都结束采集并请求下使能。
若主站完全停止交换 PDO，程序无法确认物理驱动器已下使能，会报告确认失败。
`--check_only` 采用 1 ms 网格预检，连接后还会按实际总线周期复检，运行时也逐点检查目标。
该网格检查不宣称是整个连续轨迹的数学极值证明。

## 单关节摩擦采集

在 Studio 生成单关节摩擦轨迹后，使用导出的 `friction_protocol.json`。在 Hardware 页选择「摩擦采集」，也可在远端终端直接运行以下命令。

```bash
./build/bin/dynamicsIdMain --check_only \
  --hardware=/absolute/path/hardware.yaml \
  --friction_protocol=/absolute/path/friction_protocol.json

sudo -- ./build/bin/dynamicsIdMain --id=1 \
  --hardware=/absolute/path/hardware.yaml \
  --friction_protocol=/absolute/path/friction_protocol.json \
  --output=/absolute/path/friction_measurements.csv
```

预检核对协议和硬件 YAML 中的关节映射、位置、速度、加速度及 jerk 限制，并打印起始姿态。采集前停止占用目标驱动器的控制程序，保留 EtherCAT 主站，确认各轴已下使能且静止，并确认当前姿态到起始姿态的关节空间直线路径可通行。程序在使能后用平滑梯形速度曲线同步移动各轴到协议的 `initial_pose`。每轴速度上限为 0.2 rad/s 和硬件限速的较小值，按硬件加速度和 jerk 限制规划，起点与终点的速度、加速度均为零。到位并停稳后才记录。采集阶段只有协议指定的轴往返，其余轴保持协议姿态。速度档和重复次数来自协议。

命令每个主站周期更新。记录使用协议采样率，上限为主站频率。CSV 包含实际单调时间 `time`、所对应的轨迹时间 `reference_time`、`repeat/pair/sweep/phase/target_velocity` 和各轴实测 `q_i/dq_i/tau_i`。其中 `target_velocity` 用于区分速度档，辨识速度来自驱动器反馈 `dq_i`。驱动力矩 `tau_i` 使用硬件配置的 `torque_per_unit` 换算。旁路 `.meta.yaml` 保存实验轴、标称主站周期、换算参数和完成状态。

## Studio 与模型导出

Studio 选择 CSV 的 `tau_i` 力矩列，配置 rad、rad/s 和秒，不启用电流输入换算。
导出整机辨识结果 `identification.json`、`identification.npz` 和 `friction_model.json`。

```bash
# 需要 Python 3 与 NumPy；也可使用 Studio 的 Python 环境。
python3 examples/dynamics_id/export_impedance_model.py \
  /absolute/path/identification_run \
  /absolute/path/rigid_model.json
```

### export_impedance_model.py 的作用

Studio 的辨识输出使用基参数 `β`，并保存对应的参数基矩阵 `P`。
该工具在离线阶段计算 `rigid_parameters = P @ β`，使 C++ 无需引入 NumPy NPZ 解析依赖。
控制器启动时加载 JSON，周期内计算：

```text
rigidTorque = Y(q, dq, 0) * rigid_parameters
            = Y(q, dq, 0) * P * β
```

`Pβ` 是参与回归计算的参数向量。脚本不重新辨识、不做各连杆物理惯量恢复，
也不写入或修改 URDF；该向量不应直接当作一套已验证物理可行的连杆惯性配置。

设关节数为 `n`、基参数数为 `r`，输入和输出如下：

| 文件 | 读取/写入内容 |
| --- | --- |
| 输入 `identification.json` | 收敛状态、关节名称、URDF 指纹、`base_parameters` 与参数数量 |
| 输入 `identification.npz` | `P`（`10n × r`）与 `base`（`r` 维） |
| 输出 `rigid_model.json` | `schema`、`urdf_hash`、`joint_names`、`rigid_parameters`（`10n` 维） |

输出文件名可自定义。输出父目录需已存在；脚本采用排他创建，已有文件不会被覆盖。
输入必须来自同一次辨识结果，脚本检查：

- 辨识已收敛，关节名称非空且不重复。
- `P`、`β` 形状正确且数值有限。
- JSON 中的 `β` 与 NPZ 中的 `base` 一致。
- `P` 的列满足正交归一条件。

`friction_model.json` 不经过该脚本，直接使用同次 Studio 结果。
原始 URDF 也直接保留。阻抗配置中的模型与硬件路径分别指向：

```yaml
urdf: /absolute/path/original_robot.urdf
rigid_model: /absolute/path/rigid_model.json
friction: /absolute/path/identification_run/friction_model.json
hardware: /absolute/path/hardware.yaml
```

完整配置还需要增益与限制数组，见[配置模板](../../config/identified_impedance.yaml)。
控制器启动时验证 URDF 指纹、关节顺序和限位。当前支持有界单自由度 revolute 模型，
不支持浮动基座、mimic 或负载辨识模型。

### 常见导出问题

| 提示/现象 | 处理 |
| --- | --- |
| 找不到 `numpy` | 使用安装了 NumPy 的 Python 环境，例如 Studio 的环境 |
| `Identification has not converged` | 检查辨识结果的收敛情况，不修改结果标志绕过检查 |
| `Invalid or mismatched Studio P/beta/joint names` | 核对 JSON/NPZ 是否来自同一次任务，是否完整 |
| 输出文件已存在 | 指定一个新的输出文件名 |
| 控制器报告 URDF hash mismatch | 使用辨识时的同一份原始 URDF |

## 阻抗验证

复制并填写 `config/identified_impedance.yaml`，其中模型文件路径相对于该 YAML。
模板没有附带实际辨识参数；需要提供原始 URDF、导出的刚体 JSON 和摩擦 JSON。

```bash
./build/bin/jointImpedanceVelocityMain \
  --config=/absolute/path/identified_impedance.yaml --check_only

# 先使能并用 CSP 保持 5 秒，再保持使能切到 CST 验证 5 秒。
./build/bin/jointImpedanceVelocityMain --id=0 \
  --config=/absolute/path/identified_impedance.yaml \
  --duration=5 --output=/absolute/path/impedance.csv
```

用 CSP 使能并保持启动姿态 5 秒。最后 0.5 秒的各轴速度及位置误差须分别在 0.02 rad/s 和 0.02 rad 内。
停稳后锁存当前位置作为 CST 目标，仅用该姿态的模型重力力矩预置，再保持使能切换模式。
通过 `0x6061` 和 `0x6041` 的力矩目标跟随位确认 CST 生效，随后按 `Y(q,dq,0) Pβ + friction_scale * friction + Kp(qDesired-q) - Kd*dq` 接管阻抗控制。
YAML 的 `friction_scale` 仅在 CST 接管后生效，设为 `0` 可进行关闭摩擦补偿的基线验证。
CSP 的实测保持力矩仅用于诊断。力矩幅值限制为 Nm，CST 周期力矩变化率限制为 Nm/s。

`--duration` 从 CST 接管后开始计时，`0` 持续到信号退出。`--max_cycle_gap` 默认 0.020 s。
固定容量诊断缓存保留最后 512 个周期，停机后写盘，包含实测 q/dq/tau、目标、
刚体与摩擦分量、请求和下发力矩。`computed/written` 标记本周期是否完成计算/写 PDO，
`written` 不代表驱动器已执行命令；未完成计算时分量列不应解释为有效模型结果。
记录中断期间，`sent` 保留上一成功写入的命令。`csp_hold_tau_i` 是切换前停稳窗口中的实测力矩均值。

控制器接口支持实测温度，但此保持程序尚无温度反馈接线。
带非零温度斜率的模型可以离线检查，在线执行会在连接前拒绝，不能用常温冒充实测温度。
旧 `--sim`、HTTP、`rated_torque` 和 Robot 配置参数不再使用；仿真使用兼容 v2 主站的实例 ID。

## 单臂传感器力矩与辨识重力对照

`leftArmTorqueCompareMain` 和 `rightArmTorqueCompareMain` 分别以只读方式接入左臂（ID 0）和右臂（ID 1）的 EtherCAT 主站。
它读取关节实际位置、速度、状态字和 `0x20A0:00`，按硬件 YAML 中的
`transform.sensor_torque` 使用 `(pdo_mv - offset_mv) * nm_per_mv` 计算 N·m。模型沿用辨识导出的
`rigid_model.json` 及匹配的 URDF，计算同一姿态的 `Y(q,0,0)·Pβ` 重力项。
同帧读取有符号的驱动器实际力矩 `0x6077:00`，按 `raw / torque_per_unit` 换算为 N·m，
与整机辨识采集的驱动器反馈使用同一换算。该数值是驱动器反馈，可用于与传感器交叉对照。
主站须已处于 OP。程序以约 100 Hz 采样，驱动器在使能或下使能状态均可采集。程序通过
只读映射记录状态字，主站退出 OP 或心跳中断时结束采集。

```bash
cmake --build build/dualarm --target leftArmTorqueCompareMain rightArmTorqueCompareMain -j2
./build/dualarm/bin/leftArmTorqueCompareMain --config=/absolute/path/identified_impedance_left.yaml \
  --duration=10 --output=/absolute/path/left_arm_torque_compare.csv
./build/dualarm/bin/rightArmTorqueCompareMain --config=/absolute/path/identified_impedance.yaml --check_only
./build/dualarm/bin/rightArmTorqueCompareMain --config=/absolute/path/identified_impedance.yaml \
  --duration=10 --output=/absolute/path/right_arm_torque_compare.csv
python3 examples/dynamics_id/plot_sensor_torque_comparison.py \
  /absolute/path/right_arm_torque_compare.csv /absolute/path/right_arm_torque_compare.png
```

CSV 每行记录一个关节的角度、速度、状态字、传感器原始 mV、传感器力矩、预测重力力矩和差值，
以及驱动器原始码值 `drive_torque_raw` 和换算后的 `drive_torque_nm`。
全臂速度绝对值均不超过 0.01 rad/s 的采样标记为静止。绘图脚本需要 Matplotlib，
逐轴绘制 CSV 中的力矩曲线，并用静止且电压非零的读数统计传感器与模型的差值。
下使能时抱闸和外部支撑可能参与承载，
静态差值适合检查零点、符号和量级，动态辨识精度需另用运动数据验证。

## 离线验证

```bash
cmake --build build --target identified_hardware_test identification_execution_test shared_memory_config_test -j2
ctest --test-dir build -R '^(identified_hardware_test|identification_execution_test|dynamics_id_check_test|identified_impedance_check_test|shared_memory_config_test)$' --output-on-failure
python3 test/identified_export_test.py
```

测试使用独立共享内存实例模拟 PDO/状态字，不连接真实机器人。
包括 Studio 数值参考、关节顺序、CSP 采集、CST 预置、力矩比例、非零位置偏移、缺失 PDO 和断流停机。
