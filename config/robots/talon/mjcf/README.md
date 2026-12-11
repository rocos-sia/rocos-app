# Talon MuJoCo 资料

| 文件 | 作用 |
| --- | --- |
| [scene.xml](scene.xml) | 场景入口，包含 `talon.xml`、地面、灯光 |
| [talon.xml](talon.xml) | 七关节模型，7 个位置执行器，网格来自 `../meshes/` |
| [mujoco.yaml](mujoco.yaml) | rocos-mujoco 启动模板，硬件来自 `../hardware.yaml` |

启动模板的共享内存 ID 为 0、周期 1000 μs、`visualize: true`。以下命令从资源仓库根目录执行，程序需另外安装：

```bash
rocos_mujoco_sim --config config/robots/talon/mjcf/mujoco.yaml
```

Talon 的 [robot.yaml](../robot.yaml) 当前选择 ECM。若让 App 连接此仿真器，需要通过 rocos-cfg 配置 `master_type: mujoco` 和对应 App 连接参数，并让 ID/周期一致；仅启动本目录的仿真器不会自动更改 App 入口。

MJCF 关节范围与 URDF/hardware 的七轴位置限位一致，控制目标范围同关节范围；物理步长为 0.001 s。每个连杆有独立的碰撞 geom（group 3，复用原 STL 的凸包），与地面/环境接触；不启用未验证的连杆间自碰撞。位置伺服增益保留，速度/力矩限制仍由控制器负责，碰撞约束不是物理安全保证。新增实测结果应放到设备档案。
