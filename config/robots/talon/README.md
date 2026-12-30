# Talon 七轴机械臂

| 项目 | 内容 |
| --- | --- |
| 型号名称 | `talon` |
| 配置版本 | `robot.yaml` 中现有 `1.0.0` |
| 模型链 | `base_link → link_7` |
| 驱动 | `joint_1` 至 `joint_7`，ID 0–6，单位 rad |
| App 默认后端 | ECM，主站 ID 0，周期 1000 μs |
| 设备档案 | [talon_001](../../devices/talon_001/device.yaml) |

## 文件

| 文件或目录 | 作用 |
| --- | --- |
| [robot.yaml](robot.yaml) | 选择 URDF、硬件和 App 主站配置 |
| [hardware.yaml](hardware.yaml) | 驱动 ID、joint_name、PDO 名称、换算、限位与加速度/jerk |
| [ecm.yaml](ecm.yaml) | App 所读的 `master` 配置，ECM 授权留空 |
| [eni7.xml](eni7.xml) | 当前七轴拓扑的原始 ENI |
| [robot.urdf](robot.urdf) | 七轴几何、模型关节限位及惯性参数 |
| [meshes/](meshes/) | `base_link.STL` 与 `link_1.STL` 至 `link_7.STL`，共 8 个 STL 原始网格（碰撞模型）；对应 8 个 `.glb` 为内嵌 PBR 材质和纹理的视觉模型 |
| [mjcf/](mjcf/README.md) | MuJoCo 模型、场景和仿真启动模板 |

## 使用

根目录 [app.yaml](../../app.yaml) 是 Talon App 模板；通过 rocos-cfg 选择实际设备、主站、网卡及相关路径后再使用。本目录 [ecm.yaml](ecm.yaml) 供 App 读取。[igh.yaml](igh.yaml) 是独立主站模板，内含相对路径 `robots/talon/eni7.xml`，部署时需按实际文件位置核对，不能直接替代 App 的 `master_config`。

URDF 使用 `package://self_robot_description/meshes/...` 引用本型号 mesh；visual 使用 `.glb`，collision 保留原 `.STL`。GLB 使用 glTF 标准 Y-up 坐标约定，由支持 GLB 的 URDF 查看器转换到 URDF Z-up。保持整个目录一起复制。硬件 PDO 名称及 ENI 对应已有总线资料，现场工程应选取与实际设备一致的配置。

MJCF 与 URDF 的七轴位置限位统一，仿真伺服参数保留。MJCF 物理步长为 1 ms，连杆使用独立的地面碰撞几何体。实测零点、运动学和动力学参数进入对应设备档案，不写回通用型号目录。

## 来源

视觉 GLB 由现有 STL 在 Blender 中赋予材质、UV 和自包含纹理，外观参考 [TALON 7-DoF协作机械臂](https://rocos-sia.feishu.cn/wiki/IO56wOZWEicpRpkXCB3cwHL9ndd) 宣传渲染图；原始几何、关节与碰撞模型保留。

整理自 rocos-app 的 `config/robots/talon/`。URDF 保留 SolidWorks URDF Exporter 原始注释；网格、ENI 和型号资料的独立上游许可尚未附录。本仓库未附独立的 `THIRD_PARTY_NOTICES.md`，分发前需另行核实。
